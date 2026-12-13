#include "face_tiling_internal.hpp"
#include "face_tiling_modes.hpp"

namespace face_tiling {
#include "face/face_parallel.hpp"
#include "face/single_step_layout_index.hpp"
#include "face/face_layout_graph.hpp"
#include "face/face_checkpoint.hpp"

int hardest_first_branching_search(Model& model,const Problem& pb,const CliOptions& opts) {
    if (model.lazy_type_order.empty() || model.part_priority.empty())
        throw runtime_error("UNSUPPORTED: --hardest-first requires input search geometric_packing=true "
                            "(or another mode that initializes the persistent candidate cursor)");
    SearchConfig cfg=pb.cfg;
    apply_runtime_overrides(cfg,opts);
    const double total_seconds=opts.time_sec.value_or(cfg.time_budget_sec);
    const size_t candidate_batch=max<size_t>(1,
        opts.hardest_first_batch.value_or(opts.hardest_first_probe_candidates.value_or(8)));
    const double progress_every_sec=opts.hardest_first_progress_every_sec.value_or(10.0);
    if (!(progress_every_sec>0 && progress_every_sec<=3600.0))
        throw runtime_error("INVALID: --hardest-first-progress-every-sec must be in (0,3600]");
    const size_t max_candidate_trials_per_type=opts.hardest_first_max_trials_per_frame.value_or(0);
    const bool honor_phases=opts.hardest_first_honor_phases;
    const bool dynamic_branch_order=opts.hardest_first_dynamic_branch_order;
    const size_t prefetch_candidate_cap=dynamic_branch_order
        ? max<size_t>(candidate_batch,opts.hardest_first_probe_candidates.value_or(candidate_batch))
        : candidate_batch;
    const uint64_t candidate_order_seed=static_cast<uint64_t>(max(0.0,
        floor(cfg.extra.at("candidate_order_seed").n(0))));
    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,total_seconds);

    size_t total_parts=0;
    for (const auto& part : pb.parts) total_parts+=static_cast<size_t>(part.quantity);

    // Load the optional warm-start seed.  A seed is only a diagnostic warm
    // start; the product mode still starts from the empty box by default.
    Layout current_layout;
    vector<int> remaining;
    if (!opts.hardest_first_seed.empty()) {
        current_layout=load_partial_seed_layout(model,opts.hardest_first_seed,remaining,"hardest-first seed");
        if (current_layout.size()>=total_parts)
            throw runtime_error("INVALID: --hardest-first-seed already contains a complete inventory");
    } else {
        remaining.resize(pb.parts.size());
        for (size_t t=0;t<remaining.size();++t) remaining[t]=pb.parts[t].quantity;
    }
    size_t initial_seed_parts=current_layout.size();
    Layout best_layout=current_layout;
    Layout found_layout;
    double accumulated_elapsed_sec=0;
    bool resumed=false;

    const auto static_info=score_part_difficulty(pb,model.width*model.depth);
    vector<size_t> static_order(static_info.size());
    iota(static_order.begin(),static_order.end(),0);
    stable_sort(static_order.begin(),static_order.end(),[&](size_t a,size_t b) {
        return more_difficult(static_info,pb,a,b);
    });
    // Optional diagnostic/portfolio order: place the listed type IDs first in
    // exactly that order, followed by types ranked by footprint.
    bool forced_type_order=false;
    const auto& forced=cfg.extra.has("difficulty_type_order") ? cfg.extra.at("difficulty_type_order")
                                                            : cfg.extra.at("priority_types");
    if (forced.is_arr()) {
        map<string,size_t> rank;
        size_t next_rank=0;
        for (const auto& idj : forced.a()) {
            const string id=idj.s();
            if (rank.emplace(id,next_rank).second) ++next_rank;
        }
        if (!rank.empty()) {
            forced_type_order=true;
            stable_sort(static_order.begin(),static_order.end(),[&](size_t a,size_t b) {
                auto ra=rank.find(pb.parts[a].id), rb=rank.find(pb.parts[b].id);
                const size_t va=ra==rank.end()?numeric_limits<size_t>::max():ra->second;
                const size_t vb=rb==rank.end()?numeric_limits<size_t>::max():rb->second;
                if (va!=vb) return va<vb;
                return more_difficult(static_info,pb,a,b);
            });
        }
    }

    struct DepthStat {
        uint64_t states=0,type_branch_attempts=0,type_branch_prunes=0;
        uint64_t candidate_trials=0,candidate_batches=0,backtracks=0;
        uint64_t verification_failures=0;
    };
    struct TypeStat {
        uint64_t branches=0,with_candidates=0,no_candidate_finished=0,no_candidate_incomplete=0;
        uint64_t candidate_trials=0,subtree_failures=0,trial_caps_hit=0,generation_budget_hits=0;
        uint64_t candidate_batches=0;
        PlacementDiagnostics diagnostics;
    };
    struct SearchStats {
        uint64_t states=0,type_branch_attempts=0,type_branch_prunes=0;
        uint64_t branches_with_candidates=0,branches_no_candidate_finished=0;
        uint64_t branches_no_candidate_incomplete=0;
        uint64_t candidate_trials=0,candidate_batches=0,subtree_failures=0;
        uint64_t backtracks=0,trial_caps_hit=0,generation_budget_hits=0,verification_failures=0;
        uint64_t async_started=0,async_merged_batches=0,async_merged_candidates=0,async_no_worker=0;
        size_t max_depth=0,max_backtrack_depth=0,best_partial_parts=0;
        double candidate_generation_sec=0;
        bool timed_out=false,found=false;
    } stats;
    stats.best_partial_parts=current_layout.size();
    map<size_t,DepthStat> depth_stats;
    map<size_t,TypeStat> type_stats;
    Json zero_events(Json::Array{});
    map<size_t,map<size_t,PlacementDiagnostics>> zero_rejections_by_depth_type;
    map<size_t,map<size_t,uint64_t>> zero_probe_count_by_depth_type;
    Json found_validation(Json::Object{});
    auto note_best=[&](const Layout& layout) {
        if (layout.size()>stats.best_partial_parts) {
            stats.best_partial_parts=layout.size();
            best_layout=layout;
        }
    };
    auto exact_validate_layout=[&](const Layout& layout) {
        Json v(Json::Object{});
        bool ok=true;
        string reason;
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) {
            if (tile.type>=counts.size()) {ok=false;reason="unknown type";break;}
            if (--counts[tile.type]<0) {ok=false;reason="too many instances of "+pb.parts[tile.type].id;break;}
        }
        if (ok) for (size_t t=0;t<counts.size();++t) if (counts[t]!=0) {
            ok=false; reason="missing type "+pb.parts[t].id; break;
        }
        Layout prior;
        if (ok) {
            prior.reserve(layout.size());
            for (size_t i=0;i<layout.size();++i) {
                const auto& tile=layout[i];
                if (!model.fits(tile,prior,true)) {
                    ok=false;
                    reason="exact polygon/bounds/support verification failed at placement "+
                           to_string(i+1)+" ("+pb.parts[tile.type].id+")";
                    break;
                }
                prior.push_back(tile);
            }
        }
        v["passed"]=ok;
        v["reason"]=reason;
        v["parts"]=static_cast<int64_t>(layout.size());
        v["exact_polygon_bounds_and_collision_recheck"]=ok;
        v["exact_horizontal_support_recheck"]=ok;
        v["side_contact_constraint"]="enforced while generating each candidate from contact equations";
        v["inventory_complete"]=ok;
        v["height_mm"]=layout_height(layout);
        return v;
    };
    auto poses_json=[&](const Layout& layout) {
        Json poses(Json::Object{});
        poses["schema"]="face-layout-poses/v1";
        Json placements(Json::Array{});
        for (const auto& tile : layout) placements.push_back(probe_tile_json(model,tile));
        poses["placements"]=move(placements);
        return poses;
    };

    // -----------------------------------------------------------------------
    // Explicit DFS stack.  Every frame is serializable: it stores the type
    // cursor at this state, the active type branch, the lazy candidate producer
    // cursor, the append-only candidate list and the next candidate index.
    // -----------------------------------------------------------------------
    struct PrefetchedBranch {
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        uint64_t batches=0;
        double generation_sec=0;
        bool any_candidates=false;
        bool timed_out=false;
        bool cap_hit=false;
    };
    struct AsyncCandidateResult {
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        uint64_t batches=0;
        double generation_sec=0;
        bool interrupted=false;
        bool timed_out=false;
    };
    struct Frame {
        size_t depth=0;
        size_t type_cursor=0;
        bool state_counted=false;
        bool has_active=false;
        size_t active_type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        size_t next=0;
        uint64_t trials=0,batches=0;
        double generation_sec=0;
        bool any_candidates=false;
        bool prefetch_done=false;
        bool branch_order_ready=false;
        vector<size_t> branch_order;
        vector<PrefetchedBranch> prefetched;
        // While the main thread explores a child subtree, at most one batch
        // for this frame can be generated by a worker.  The producer is moved
        // into the future and merged back at the next safe point.
        bool async_running=false;
        std::future<AsyncCandidateResult> async_future;
    };
    vector<Frame> frames;
    size_t root_depth=current_layout.size();

    auto encode_layout_json=[&](const Layout& layout) {
        Json arr(Json::Array{});
        for (const auto& tile : layout) arr.push_back(probe_tile_json(model,tile));
        return arr;
    };
    auto decode_checkpoint_tile=[&](const Json& row,Tile& tile,string& why)->bool {
        if (!row.is_obj()) {why="tile is not an object";return false;}
        const string id=row.at("type_id").s();
        auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==id;});
        if (entry==pb.parts.end()) {why="unknown type id "+id;return false;}
        const size_t type=static_cast<size_t>(entry-pb.parts.begin());
        const double z=row.at("z_mm").n(numeric_limits<double>::quiet_NaN());
        const double form_index=row.at("form_index").n(-1);
        const double degrees=row.at("rotation_deg").n(numeric_limits<double>::quiet_NaN());
        const auto& position=row.at("position_mm");
        if (form_index>=0 && form_index<model.shapes[type].size() && floor(form_index)==form_index &&
            std::isfinite(degrees) && position.is_arr() && position.a().size()==3 &&
            std::isfinite(z)) {
            const size_t fi=static_cast<size_t>(form_index);
            const auto& form=model.shapes[type][fi];
            const double angle=remainder(degrees,360.0)*PI/180.0;
            Poly rotated=Model::rotate(form.poly,cos(angle),sin(angle));
            const Vec2 origin{position[0].n(),position[1].n()};
            Poly world=translate_poly(rotated,origin);
            tile=Tile(type,move(world),z,row.at("height_mm").n(form.height),
                row.at("third_face_gap_mm").is_num() ? optional<double>(row.at("third_face_gap_mm").n()) : nullopt,
                static_cast<int>(row.at("preferred_side_contacts").n(0)),
                row.at("side_overlap_score").n(0));
            tile.has_profile_pose=true;
            tile.profile_form_index=fi;
            tile.profile_c=cos(angle);
            tile.profile_s=sin(angle);
            tile.profile_origin=origin;
        } else {
            if (!row.at("outer_mm").is_arr()) {why="tile has no form pose or outer outline";return false;}
            Poly poly{read_points(row.at("outer_mm"),"checkpoint tile outer"),{}};
            ensure_winding(poly.outer,true);
            for (const auto& ring : row.at("holes_mm").a()) {
                auto hole=read_points(ring,"checkpoint tile hole");
                ensure_winding(hole,false);
                poly.holes.push_back(move(hole));
            }
            const double height=row.at("height_mm").n(numeric_limits<double>::quiet_NaN());
            if (!std::isfinite(z) || !(height>0)) {why="tile has invalid z/height";return false;}
            tile=Tile(type,move(poly),z,height);
        }
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        return true;
    };
    auto decode_checkpoint_layout=[&](const Json& arr,Layout& out,string& why)->bool {
        if (!arr.is_arr()) {why="layout is not an array";return false;}
        out.clear();
        for (const auto& row : arr.a()) {
            Tile tile(0,Poly{{{0,0},{1,0},{1,1},{0,1}},{}},0,1);
            if (!decode_checkpoint_tile(row,tile,why)) return false;
            if (!model.fits(tile,out)) {why="checkpoint layout placement failed exact geometry check";return false;}
            out.push_back(move(tile));
        }
        return true;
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
    auto producer_from_json=[&](const Json& j,ProbeCandidateProducer& producer,string& why)->bool {
        if (!j.is_obj()) {why="producer is not an object";return false;}
        producer=ProbeCandidateProducer{};
        producer.initialized=j.at("initialized").b(false);
        producer.finished=j.at("finished").b(false);
        producer.batches=static_cast<uint64_t>(max(0.0,j.at("batches").n(0)));
        producer.matches=static_cast<uint64_t>(max(0.0,j.at("matches").n(0)));
        const auto& cursor=j.at("cursor");
        const auto& after=cursor.at("after");
        for (size_t k=0;k<producer.cursor.after.size();++k)
            producer.cursor.after[k]=static_cast<size_t>(max(0.0,after[k].n(0)));
        producer.cursor.started=cursor.at("started").b(false);
        producer.cursor.positioned=cursor.at("positioned").b(false);
        producer.cursor.finished=cursor.at("finished").b(false);
        producer.cursor.at_type_start=cursor.at("at_type_start").b(false);
        producer.cursor.single_type=cursor.at("single_type").b(false);
        const Json& circle_origins=cursor.at("analytic_circle_origins");
        if (circle_origins.is_arr()) {
            for (const auto& row : circle_origins.a()) {
                if (!row.is_arr()||row.a().size()<3) continue;
                producer.cursor.analytic_circle_origins.emplace(
                    static_cast<int64_t>(llround(row.a()[0].n(0))),
                    static_cast<int64_t>(llround(row.a()[1].n(0))),
                    static_cast<int64_t>(llround(row.a()[2].n(0))));
            }
        }
        return true;
    };
    auto frame_to_json=[&](const Frame& frame) {
        Json j(Json::Object{});
        j["depth"]=static_cast<int64_t>(frame.depth);
        j["type_cursor"]=static_cast<int64_t>(frame.type_cursor);
        j["state_counted"]=frame.state_counted;
        j["has_active"]=frame.has_active;
        if (frame.has_active) j["active_type"]=pb.parts[frame.active_type].id;
        j["next"]=0;
        j["trials"]=static_cast<int64_t>(frame.trials);
        j["batches"]=static_cast<int64_t>(frame.batches);
        j["generation_sec"]=frame.generation_sec;
        j["any_candidates"]=frame.any_candidates;
        Json candidates(Json::Array{});
        // Candidates before frame.next have already been moved into placement
        // attempts; their Tile objects are moved-from.  Only the untried suffix
        // is needed to resume this branch.
        for (size_t i=frame.next;i<frame.candidates.size();++i) {
            const Tile& tile=frame.candidates[i];
            Json row=probe_tile_json(model,tile);
            if (tile.third_gap) row["third_face_gap_mm"]=*tile.third_gap;
            row["preferred_side_contacts"]=static_cast<int64_t>(tile.preferred_side_contacts);
            row["side_overlap_score"]=tile.side_overlap_score;
            candidates.push_back(move(row));
        }
        j["candidates"]=move(candidates);
        j["producer"]=producer_to_json(frame.producer);
        j["prefetch_done"]=frame.prefetch_done;
        j["branch_order_ready"]=frame.branch_order_ready;
        Json branch_order(Json::Array{});
        for (size_t type : frame.branch_order) branch_order.push_back(pb.parts[type].id);
        j["branch_order"]=move(branch_order);
        Json prefetched(Json::Array{});
        for (const auto& branch : frame.prefetched) {
            Json b(Json::Object{});
            b["type_id"]=pb.parts[branch.type].id;
            b["batches"]=static_cast<int64_t>(branch.batches);
            b["generation_sec"]=branch.generation_sec;
            b["any_candidates"]=branch.any_candidates;
            b["timed_out"]=branch.timed_out;
            b["cap_hit"]=branch.cap_hit;
            Json branch_candidates(Json::Array{});
            for (const auto& tile : branch.candidates) {
                Json row=probe_tile_json(model,tile);
                if (tile.third_gap) row["third_face_gap_mm"]=*tile.third_gap;
                row["preferred_side_contacts"]=static_cast<int64_t>(tile.preferred_side_contacts);
                row["side_overlap_score"]=tile.side_overlap_score;
                branch_candidates.push_back(move(row));
            }
            b["candidates"]=move(branch_candidates);
            b["producer"]=producer_to_json(branch.producer);
            prefetched.push_back(move(b));
        }
        j["prefetched"]=move(prefetched);
        return j;
    };

    const string checkpoint_path=opts.checkpoint.empty()
        ? (fs::path(opts.output)/"hardest_first_checkpoint.json").string()
        : opts.checkpoint;
    const double checkpoint_interval=opts.checkpoint_every_sec.value_or(30.0);
    auto elapsed_total_now=[&] {
        return accumulated_elapsed_sec + chrono::duration<double>(chrono::steady_clock::now()-started).count();
    };
    function<void()> save_checkpoint;
    save_checkpoint=[&] {
        Json checkpoint(Json::Object{});
        checkpoint["schema"]="face-tiling-hardest-first-checkpoint/v1";
        checkpoint["static_score"]=part_difficulty_metric;
        checkpoint["full_input_hash"]=pb.full_hash;
        checkpoint["fixed_input_hash"]=pb.fixed_hash;
        checkpoint["root_depth"]=static_cast<int64_t>(root_depth);
        checkpoint["seed_parts"]=static_cast<int64_t>(initial_seed_parts);
        checkpoint["elapsed_sec_total"]=elapsed_total_now();
        checkpoint["exhausted"]=frames.empty() && !stats.found;
        Json rem(Json::Array{});
        for (int value : remaining) rem.push_back(static_cast<int64_t>(value));
        checkpoint["remaining"]=move(rem);
        checkpoint["current_layout"]=encode_layout_json(current_layout);
        checkpoint["best_layout"]=encode_layout_json(best_layout);
        checkpoint["statistics"]=Json(Json::Object{
            {"state_expansions",static_cast<int64_t>(stats.states)},
            {"type_branch_attempts",static_cast<int64_t>(stats.type_branch_attempts)},
            {"type_branch_prunes",static_cast<int64_t>(stats.type_branch_prunes)},
            {"branches_with_candidates",static_cast<int64_t>(stats.branches_with_candidates)},
            {"branches_no_candidate_finished",static_cast<int64_t>(stats.branches_no_candidate_finished)},
            {"branches_no_candidate_incomplete",static_cast<int64_t>(stats.branches_no_candidate_incomplete)},
            {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
            {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
            {"subtree_failures",static_cast<int64_t>(stats.subtree_failures)},
            {"backtracks",static_cast<int64_t>(stats.backtracks)},
            {"trial_caps_hit",static_cast<int64_t>(stats.trial_caps_hit)},
            {"generation_budget_hits",static_cast<int64_t>(stats.generation_budget_hits)},
            {"verification_failures",static_cast<int64_t>(stats.verification_failures)},
            {"max_depth",static_cast<int64_t>(stats.max_depth)},
            {"max_backtrack_depth",static_cast<int64_t>(stats.max_backtrack_depth)},
            {"best_partial_parts",static_cast<int64_t>(stats.best_partial_parts)},
            {"candidate_generation_sec",stats.candidate_generation_sec},
            {"async_started",static_cast<int64_t>(stats.async_started)},
            {"async_merged_batches",static_cast<int64_t>(stats.async_merged_batches)},
            {"async_merged_candidates",static_cast<int64_t>(stats.async_merged_candidates)},
            {"async_no_worker",static_cast<int64_t>(stats.async_no_worker)}});
        Json saved_frames(Json::Array{});
        for (size_t fi=0;fi<frames.size();++fi) {
            saved_frames.push_back(frame_to_json(frames[fi]));
        }
        checkpoint["frames"]=move(saved_frames);
        const string text=json_dump(checkpoint,2);
        write_text_atomic(checkpoint_path,text);
    };

    if (!opts.resume.empty()) {
        Json checkpoint=parse_json_file(opts.resume);
        if (checkpoint.at("schema").s()!="face-tiling-hardest-first-checkpoint/v1")
            throw runtime_error("CHECKPOINT: expected face-tiling-hardest-first-checkpoint/v1");
        if (checkpoint.at("static_score").s()!=part_difficulty_metric)
            throw runtime_error("CHECKPOINT: resume requires the same part difficulty scoring policy");
        if (checkpoint.at("full_input_hash").s()!=pb.full_hash)
            throw runtime_error("CHECKPOINT: full input hash mismatch for hardest-first resume");
        resumed=true;
        accumulated_elapsed_sec=checkpoint.at("elapsed_sec_total").n(0);
        initial_seed_parts=static_cast<size_t>(max(0.0,checkpoint.at("seed_parts").n(0)));
        root_depth=static_cast<size_t>(max(0.0,checkpoint.at("root_depth").n(0)));
        string why;
        if (!decode_checkpoint_layout(checkpoint.at("current_layout"),current_layout,why))
            throw runtime_error("CHECKPOINT: current layout invalid: "+why);
        if (!decode_checkpoint_layout(checkpoint.at("best_layout"),best_layout,why))
            throw runtime_error("CHECKPOINT: best layout invalid: "+why);
        remaining.assign(pb.parts.size(),0);
        const auto& rem=checkpoint.at("remaining");
        if (!rem.is_arr() || rem.a().size()!=remaining.size())
            throw runtime_error("CHECKPOINT: remaining inventory shape mismatch");
        for (size_t t=0;t<remaining.size();++t)
            remaining[t]=(int)llround(rem[t].n(0));
        const auto& s=checkpoint.at("statistics");
        auto getu=[&](const char* key)->uint64_t {
            return static_cast<uint64_t>(max(0.0,s.at(key).n(0)));
        };
        stats.states=getu("state_expansions");
        stats.type_branch_attempts=getu("type_branch_attempts");
        stats.type_branch_prunes=getu("type_branch_prunes");
        stats.branches_with_candidates=getu("branches_with_candidates");
        stats.branches_no_candidate_finished=getu("branches_no_candidate_finished");
        stats.branches_no_candidate_incomplete=getu("branches_no_candidate_incomplete");
        stats.candidate_trials=getu("candidate_trials");
        stats.candidate_batches=getu("candidate_batches");
        stats.subtree_failures=getu("subtree_failures");
        stats.backtracks=getu("backtracks");
        stats.trial_caps_hit=getu("trial_caps_hit");
        stats.generation_budget_hits=getu("generation_budget_hits");
        stats.verification_failures=getu("verification_failures");
        stats.max_depth=static_cast<size_t>(getu("max_depth"));
        stats.max_backtrack_depth=static_cast<size_t>(getu("max_backtrack_depth"));
        stats.best_partial_parts=static_cast<size_t>(getu("best_partial_parts"));
        stats.candidate_generation_sec=s.at("candidate_generation_sec").n(0);
        stats.async_started=getu("async_started");
        stats.async_merged_batches=getu("async_merged_batches");
        stats.async_merged_candidates=getu("async_merged_candidates");
        stats.async_no_worker=getu("async_no_worker");
        stats.timed_out=false;
        stats.found=false;
        const auto& frame_arr=checkpoint.at("frames");
        if (!frame_arr.is_arr()) throw runtime_error("CHECKPOINT: frames must be an array");
        frames.clear();
        for (const auto& fj : frame_arr.a()) {
            Frame frame;
            frame.depth=static_cast<size_t>(max(0.0,fj.at("depth").n(0)));
            frame.type_cursor=static_cast<size_t>(max(0.0,fj.at("type_cursor").n(0)));
            frame.state_counted=fj.at("state_counted").b(false);
            frame.has_active=fj.at("has_active").b(false);
            if (frame.has_active) {
                const string active_id=fj.at("active_type").s();
                auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==active_id;});
                if (entry==pb.parts.end()) throw runtime_error("CHECKPOINT: unknown active type "+active_id);
                frame.active_type=static_cast<size_t>(entry-pb.parts.begin());
                if (!producer_from_json(fj.at("producer"),frame.producer,why))
                    throw runtime_error("CHECKPOINT: bad candidate producer: "+why);
                const auto& cj=fj.at("candidates");
                if (!cj.is_arr()) throw runtime_error("CHECKPOINT: candidates must be an array");
                for (const auto& row : cj.a()) {
                    Tile tile(0,Poly{{{0,0},{1,0},{1,1},{0,1}},{}},0,1);
                    if (!decode_checkpoint_tile(row,tile,why))
                        throw runtime_error("CHECKPOINT: bad candidate tile: "+why);
                    frame.candidates.push_back(move(tile));
                }
                frame.next=static_cast<size_t>(max(0.0,fj.at("next").n(0)));
                frame.trials=static_cast<uint64_t>(max(0.0,fj.at("trials").n(0)));
                frame.batches=static_cast<uint64_t>(max(0.0,fj.at("batches").n(0)));
                frame.generation_sec=fj.at("generation_sec").n(0);
                frame.any_candidates=fj.at("any_candidates").b(false);
                if (frame.next>frame.candidates.size())
                    throw runtime_error("CHECKPOINT: candidate next index exceeds candidate list");
            }
            frame.prefetch_done=fj.at("prefetch_done").b(false);
            const auto& pfj=fj.at("prefetched");
            if (pfj.is_arr()) {
                for (const auto& bj : pfj.a()) {
                    PrefetchedBranch branch;
                    const string type_id=bj.at("type_id").s();
                    auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==type_id;});
                    if (entry==pb.parts.end()) throw runtime_error("CHECKPOINT: unknown prefetched type "+type_id);
                    branch.type=static_cast<size_t>(entry-pb.parts.begin());
                    branch.batches=static_cast<uint64_t>(max(0.0,bj.at("batches").n(0)));
                    branch.generation_sec=bj.at("generation_sec").n(0);
                    branch.any_candidates=bj.at("any_candidates").b(false);
                    branch.timed_out=bj.at("timed_out").b(false);
                    branch.cap_hit=bj.at("cap_hit").b(false);
                    if (!producer_from_json(bj.at("producer"),branch.producer,why))
                        throw runtime_error("CHECKPOINT: bad prefetched producer: "+why);
                    const auto& cj=bj.at("candidates");
                    if (!cj.is_arr()) throw runtime_error("CHECKPOINT: prefetched candidates must be an array");
                    for (const auto& row : cj.a()) {
                        Tile tile(0,Poly{{{0,0},{1,0},{1,1},{0,1}},{}},0,1);
                        if (!decode_checkpoint_tile(row,tile,why))
                            throw runtime_error("CHECKPOINT: bad prefetched tile: "+why);
                        branch.candidates.push_back(move(tile));
                    }
                    frame.prefetched.push_back(move(branch));
                }
            }
            frame.branch_order_ready=fj.at("branch_order_ready").b(false);
            const auto& boj=fj.at("branch_order");
            if (boj.is_arr()) {
                for (const auto& idj : boj.a()) {
                    const string type_id=idj.s();
                    auto entry=find_if(pb.parts.begin(),pb.parts.end(),[&](const auto& part) {return part.id==type_id;});
                    if (entry==pb.parts.end()) throw runtime_error("CHECKPOINT: unknown branch-order type "+type_id);
                    frame.branch_order.push_back(static_cast<size_t>(entry-pb.parts.begin()));
                }
            }
            frames.push_back(move(frame));
        }
        if (frames.empty() && !checkpoint.at("exhausted").b(false))
            throw runtime_error("CHECKPOINT: empty frame stack without exhausted marker");
    } else {
        Frame root;
        root.depth=current_layout.size();
        frames.push_back(move(root));
    }

    // Parallel type-probe workers use independent Model instances.  The
    // current Model has legacy mutable generation flags, so sharing one Model
    // across these workers would race.  Each worker model is used by at most
    // one async task at a time; results are joined before the main DFS moves.
    const size_t worker_count=min<size_t>(max<size_t>(1,static_cast<size_t>(cfg.threads)),8);
    vector<unique_ptr<Model>> worker_models;
    if (worker_count>1) {
        worker_models.reserve(worker_count);
        for (size_t i=0;i<worker_count;++i)
            worker_models.push_back(make_unique<Model>(pb,opts.local_rect_cover,opts.cavity_constraints));
    }
    mutex worker_pool_mutex;
    vector<size_t> free_worker_indices;
    for (size_t i=0;i<worker_models.size();++i) free_worker_indices.push_back(i);
    auto acquire_worker=[&]() -> optional<size_t> {
        lock_guard<mutex> lock(worker_pool_mutex);
        if (free_worker_indices.empty()) return nullopt;
        size_t index=free_worker_indices.back();
        free_worker_indices.pop_back();
        return index;
    };
    auto release_worker=[&](size_t index) {
        lock_guard<mutex> lock(worker_pool_mutex);
        free_worker_indices.push_back(index);
    };

    auto join_frame_async=[&](Frame& frame) {
        if (!frame.async_running) return;
        AsyncCandidateResult result=frame.async_future.get();
        frame.async_running=false;
        frame.producer=move(result.producer);
        if (!result.candidates.empty()) {
            frame.any_candidates=true;
            frame.candidates.insert(frame.candidates.end(),
                make_move_iterator(result.candidates.begin()),
                make_move_iterator(result.candidates.end()));
        }
        frame.batches+=result.batches;
        frame.generation_sec+=result.generation_sec;
        stats.candidate_batches+=result.batches;
        stats.candidate_generation_sec+=result.generation_sec;
        if (result.batches) ++stats.async_merged_batches;
        stats.async_merged_candidates+=result.candidates.size();
        if (frame.active_type<type_stats.size())
            type_stats[frame.active_type].candidate_batches+=result.batches;
        if (result.timed_out) stats.timed_out=true;
    };
    auto join_all_async=[&] {
        for (auto& frame : frames)
            if (frame.async_running) join_frame_async(frame);
    };
    auto start_frame_async=[&](Frame& frame) {
        if (frame.async_running || frame.producer.finished) return;
        auto worker_index=acquire_worker();
        if (!worker_index) {++stats.async_no_worker;return;}
        ++stats.async_started;
        const size_t type=frame.active_type;
        const Layout layout_snapshot=current_layout;
        ProbeCandidateProducer producer=move(frame.producer);
        frame.producer=ProbeCandidateProducer{};
        frame.async_running=true;
        const size_t index=*worker_index;
        frame.async_future=async(launch::async,
            [&,index,type,layout_snapshot,producer=move(producer)]() mutable {
                AsyncCandidateResult result;
                Model& worker=*worker_models[index];
                worker.probe_ignore_horizontal_support=true;
                const auto task_started=chrono::steady_clock::now();
                try {
                    bool interrupted=false;
                    uint64_t batch_matches=0;
                    const auto now=chrono::steady_clock::now();
                    if (now>=deadline) {
                        result.timed_out=true;
                    } else {
                        append_probe_candidate_batch(
                            worker,layout_snapshot,type,producer,result.candidates,
                            deadline,interrupted,batch_matches,candidate_batch);
                        result.batches=1;
                        result.interrupted=interrupted;
                    }
                    worker.probe_target_type.reset();
                    result.producer=move(producer);
                    result.generation_sec=chrono::duration<double>(
                        chrono::steady_clock::now()-task_started).count();
                    release_worker(index);
                    return result;
                } catch (...) {
                    worker.probe_target_type.reset();
                    release_worker(index);
                    throw;
                }
            });
    };

    auto next_progress=started+chrono::duration_cast<chrono::steady_clock::duration>(
        chrono::duration<double>(progress_every_sec));
    auto note_progress=[&] {
        const auto now=chrono::steady_clock::now();
        if (now<next_progress) return;
        const Frame* current_frame=frames.empty() ? nullptr : &frames.back();
        size_t current_type_index=0,remaining_typen=0;
        if (current_frame && current_frame->has_active) {
            int phase=3;
            if (honor_phases) {
                for (size_t t=0;t<remaining.size();++t)
                    if (remaining[t]>0) phase=min(phase,pb.parts[t].phase);
            }
            for (size_t t : static_order) {
                if (remaining[t]<=0) continue;
                if (honor_phases && pb.parts[t].phase!=phase) continue;
                ++remaining_typen;
                if (t==current_frame->active_type) current_type_index=remaining_typen;
            }
        }
        size_t pose_known=0,pose_tried=0;
        bool async_running=false,producer_finished=false;
        size_t prefetched_ready=0;
        string active_id="none";
        if (current_frame && current_frame->has_active) {
            pose_known=current_frame->candidates.size();
            pose_tried=current_frame->trials;
            async_running=current_frame->async_running;
            producer_finished=current_frame->producer.finished;
            prefetched_ready=current_frame->prefetched.size();
            active_id=pb.parts[current_frame->active_type].id;
        }
        const auto wall_now=chrono::system_clock::to_time_t(chrono::system_clock::now());
        tm wall_tm{};
#if defined(_WIN32)
        localtime_s(&wall_tm,&wall_now);
#else
        localtime_r(&wall_now,&wall_tm);
#endif
        char wall_text[32]{};
        strftime(wall_text,sizeof(wall_text),"%Y-%m-%d %H:%M:%S",&wall_tm);
        cout<<"["<<wall_text<<"] hardest_first_live"
            <<" elapsed_sec="<<fixed<<setprecision(1)<<chrono::duration<double>(now-started).count()
            <<" accumulated_sec="<<elapsed_total_now()
            <<" parts="<<current_layout.size()<<"/"<<total_parts
            <<" type="<<current_type_index<<"/"<<remaining_typen
            <<" type_id="<<active_id
            <<" pose="<<pose_tried<<"/"<<pose_known<<"known"
            <<" async="<<(async_running?"yes":"no")
            <<" async_started="<<stats.async_started
            <<" async_merged="<<stats.async_merged_batches
            <<" async_candidates="<<stats.async_merged_candidates
            <<" producer_finished="<<(producer_finished?"yes":"no")
            <<" prefetched="<<prefetched_ready
            <<" frames="<<frames.size()
            <<" states="<<stats.states
            <<" branches="<<stats.type_branch_attempts
            <<" candidate_trials="<<stats.candidate_trials
            <<" backtracks="<<stats.backtracks
            <<" max_backtrack_depth="<<stats.max_backtrack_depth
            <<" best="<<stats.best_partial_parts<<"\n"<<flush;
        next_progress=now+chrono::duration_cast<chrono::steady_clock::duration>(
            chrono::duration<double>(progress_every_sec));
    };

    auto candidate_order_key=[&](const Tile& tile) {
        uint64_t h=candidate_order_seed^0x9e3779b97f4a7c15ULL;
        auto mix=[&](uint64_t v) {
            v+=0x9e3779b97f4a7c15ULL; v=(v^(v>>30))*0xbf58476d1ce4e5b9ULL;
            v=(v^(v>>27))*0x94d049bb133111ebULL; return v^(v>>31);
        };
        h=mix(h^(tile.type+1));
        h=mix(h^bit_cast<uint64_t>(tile.z));
        h=mix(h^bit_cast<uint64_t>(tile.height));
        h=mix(h^bit_cast<uint64_t>(tile.lo.x));
        h=mix(h^bit_cast<uint64_t>(tile.lo.y));
        for (size_t i=0;i<tile.poly().outer.size() && i<4;++i) {
            h=mix(h^bit_cast<uint64_t>(tile.poly().outer[i].x));
            h=mix(h^bit_cast<uint64_t>(tile.poly().outer[i].y));
        }
        return h;
    };
    auto reorder_untried_candidates=[&](Frame& frame) {
        if (!candidate_order_seed || frame.next>=frame.candidates.size()) return;
        sort(frame.candidates.begin()+static_cast<ptrdiff_t>(frame.next),frame.candidates.end(),
            [&](const Tile& a,const Tile& b) {
                return candidate_order_key(a)<candidate_order_key(b);
            });
    };
    auto start_next_type=[&](Frame& frame) -> bool {
        const size_t depth=current_layout.size();
        int current_phase=3;
        if (honor_phases) {
            for (size_t t=0;t<remaining.size();++t)
                if (remaining[t]>0) current_phase=min(current_phase,pb.parts[t].phase);
        }
        const vector<size_t>& active_order=(dynamic_branch_order && frame.branch_order_ready)
            ? frame.branch_order : static_order;
        while (frame.type_cursor<active_order.size()) {
            const size_t type=active_order[frame.type_cursor++];
            if (remaining[type]<=0) continue;
            if (honor_phases && pb.parts[type].phase!=current_phase) continue;
            frame.has_active=true;
            frame.active_type=type;
            auto prefetched=find_if(frame.prefetched.begin(),frame.prefetched.end(),
                [&](const PrefetchedBranch& branch) {return branch.type==type;});
            if (prefetched!=frame.prefetched.end()) {
                frame.producer=move(prefetched->producer);
                // The producer workspace belongs to a worker-model instance.
                // Keep the cursor and accepted candidates, but rebuild the
                // workspace against this process's main model on continuation.
                frame.producer.cursor.workspace.reset();
                frame.candidates=move(prefetched->candidates);
                frame.next=0;
                frame.trials=0;
                frame.batches=prefetched->batches;
                frame.generation_sec=prefetched->generation_sec;
                frame.any_candidates=prefetched->any_candidates;
                frame.prefetched.erase(prefetched);
            } else {
                frame.producer=ProbeCandidateProducer{};
                frame.candidates.clear();
                frame.next=0;
                frame.trials=0;
                frame.batches=0;
                frame.generation_sec=0;
                frame.any_candidates=false;
            }
            ++stats.type_branch_attempts;
            ++depth_stats[depth].type_branch_attempts;
            ++type_stats[type].branches;
            reorder_untried_candidates(frame);
            return true;
        }
        return false;
    };
    auto finish_active_branch=[&](Frame& frame,const string& end_reason) {
        // A branch must not be finalized while a worker still owns its producer.
        if (frame.async_running) join_frame_async(frame);
        auto& type_stat=type_stats[frame.active_type];
        const size_t depth=current_layout.size();
        type_stat.diagnostics.merge(frame.producer.diagnostics);
        ++stats.type_branch_prunes;
        ++depth_stats[depth].type_branch_prunes;
        if (frame.any_candidates) {
            ++stats.branches_with_candidates;
            ++type_stat.with_candidates;
        } else {
            if (frame.producer.finished) {
                ++stats.branches_no_candidate_finished;
                ++type_stat.no_candidate_finished;
            } else {
                ++stats.branches_no_candidate_incomplete;
                ++type_stat.no_candidate_incomplete;
            }
            zero_rejections_by_depth_type[depth][frame.active_type].merge(frame.producer.diagnostics);
            ++zero_probe_count_by_depth_type[depth][frame.active_type];
            if (zero_events.a().size()<512) {
                Json ev(Json::Object{});
                ev["depth"]=static_cast<int64_t>(depth);
                ev["type_id"]=pb.parts[frame.active_type].id;
                ev["finished"]=frame.producer.finished;
                ev["generation_sec"]=frame.generation_sec;
                ev["batches"]=static_cast<int64_t>(frame.batches);
                ev["candidate_trials"]=static_cast<int64_t>(frame.trials);
                ev["end_reason"]=end_reason;
                ev["placement_diagnostics"]=placement_diagnostics_json(frame.producer.diagnostics,true);
                zero_events.push_back(move(ev));
            }
        }
        frame.has_active=false;
    };
    auto pop_state=[&] {
        if (frames.empty()) return;
        if (frames.back().async_running) join_frame_async(frames.back());
        const size_t depth=frames.back().depth;
        frames.pop_back();
        ++stats.backtracks;
        ++depth_stats[depth].backtracks;
        stats.max_backtrack_depth=max(stats.max_backtrack_depth,depth);
        if (current_layout.size()>root_depth) {
            const size_t type=current_layout.back().type;
            ++remaining[type];
            current_layout.pop_back();
            if (!frames.empty() && frames.back().has_active) {
                ++stats.subtree_failures;
                ++type_stats[frames.back().active_type].subtree_failures;
            }
        }
    };

    auto prefetch_frame_types=[&](Frame& frame) {
        frame.prefetch_done=true;
        if (worker_models.size()<=1 || stats.timed_out) return;
        vector<size_t> types;
        int current_phase=3;
        if (honor_phases) {
            for (size_t t=0;t<remaining.size();++t)
                if (remaining[t]>0) current_phase=min(current_phase,pb.parts[t].phase);
        }
        for (size_t pos=frame.type_cursor;pos<static_order.size() && types.size()<worker_models.size();++pos) {
            const size_t type=static_order[pos];
            if (remaining[type]<=0) continue;
            if (honor_phases && pb.parts[type].phase!=current_phase) continue;
            types.push_back(type);
        }
        if (types.size()<=1) return;
        const Layout layout_snapshot=current_layout;
        vector<future<PrefetchedBranch>> futures;
        futures.reserve(types.size());
        for (size_t i=0;i<types.size();++i) {
            auto worker_index=acquire_worker();
            if (!worker_index) break;
            const size_t index=*worker_index;
            const size_t type=types[i];
            futures.push_back(async(launch::async,
                [&,index,type,layout_snapshot]() {
                    PrefetchedBranch branch;
                    branch.type=type;
                    Model& worker=*worker_models[index];
                    worker.probe_ignore_horizontal_support=true;
                    const auto task_started=chrono::steady_clock::now();
                    try {
                        const bool keep_probing=dynamic_branch_order
                            ? branch.candidates.size()<prefetch_candidate_cap
                            : branch.candidates.empty();
                        while (!branch.producer.finished && keep_probing) {
                            const auto now=chrono::steady_clock::now();
                            if (now>=deadline) {branch.timed_out=true;break;}
                            bool interrupted=false;
                            uint64_t batch_matches=0;
                            const size_t before=branch.candidates.size();
                            size_t max_add=candidate_batch;
                            if (dynamic_branch_order) {
                                const size_t left_cap=prefetch_candidate_cap-branch.candidates.size();
                                if (left_cap==0) {branch.cap_hit=true;break;}
                                max_add=min(max_add,left_cap);
                            }
                            const size_t added=append_probe_candidate_batch(
                                worker,layout_snapshot,type,branch.producer,branch.candidates,
                                deadline,interrupted,batch_matches,max_add);
                            (void)added;
                            ++branch.batches;
                            branch.generation_sec=chrono::duration<double>(
                                chrono::steady_clock::now()-task_started).count();
                            if (branch.candidates.size()>before) branch.any_candidates=true;
                            if (dynamic_branch_order && branch.candidates.size()>=prefetch_candidate_cap) {
                                branch.cap_hit=true;
                                break;
                            }
                            if (!dynamic_branch_order && !branch.candidates.empty()) break;
                            if (branch.producer.finished) break;
                            if (added==0 && !interrupted) break;
                        }
                        worker.probe_target_type.reset();
                        branch.generation_sec=chrono::duration<double>(
                            chrono::steady_clock::now()-task_started).count();
                        release_worker(index);
                        return branch;
                    } catch (...) {
                        worker.probe_target_type.reset();
                        release_worker(index);
                        throw;
                    }
                }));
        }
        if (futures.empty()) return;
        for (auto& future : futures) {
            PrefetchedBranch branch=future.get();
            stats.candidate_batches+=branch.batches;
            stats.candidate_generation_sec+=branch.generation_sec;
            type_stats[branch.type].candidate_batches+=branch.batches;
            if (branch.timed_out) stats.timed_out=true;
            frame.prefetched.push_back(move(branch));
        }
    };

    auto build_dynamic_branch_order=[&](Frame& frame) {
        frame.branch_order_ready=true;
        frame.branch_order.clear();
        frame.type_cursor=0;
        int current_phase=3;
        if (honor_phases) {
            for (size_t t=0;t<remaining.size();++t)
                if (remaining[t]>0) current_phase=min(current_phase,pb.parts[t].phase);
        }
        vector<pair<tuple<bool,size_t,size_t>,size_t>> positive;
        vector<bool> prefetched_type(pb.parts.size(),false);
        for (const auto& branch : frame.prefetched) {
            if (branch.type>=prefetched_type.size()) continue;
            prefetched_type[branch.type]=true;
            if (branch.any_candidates && !branch.candidates.empty()) {
                // Exact small candidate domains first; capped/truncated domains
                // are lower bounds and therefore sort after exhaustively known
                // small domains.
                positive.push_back({{branch.cap_hit,branch.candidates.size(),
                    static_cast<size_t>(&branch-&frame.prefetched[0])},branch.type});
            }
        }
        sort(positive.begin(),positive.end());
        for (const auto& entry : positive) frame.branch_order.push_back(entry.second);
        // Preserve exhaustive branch semantics: every other remaining type in
        // the cached static order follows the dynamically prioritized probes.
        for (size_t type : static_order) {
            if (remaining[type]<=0) continue;
            if (honor_phases && pb.parts[type].phase!=current_phase) continue;
            if (prefetched_type[type]) {
                auto found=find_if(frame.prefetched.begin(),frame.prefetched.end(),
                    [&](const PrefetchedBranch& branch) {return branch.type==type;});
                if (found!=frame.prefetched.end() && found->any_candidates) continue;
            }
            frame.branch_order.push_back(type);
        }
    };

    const auto run_started=chrono::steady_clock::now();
    auto last_checkpoint=run_started;
    model.probe_ignore_horizontal_support=true;
    while (!frames.empty()) {
        const auto now=chrono::steady_clock::now();
        if (now>=deadline) {stats.timed_out=true;break;}
        if (checkpoint_interval>0 &&
            chrono::duration<double>(now-last_checkpoint).count()>=checkpoint_interval) {
            join_all_async();
            save_checkpoint();
            last_checkpoint=now;
        }
        note_progress();
        Frame& frame=frames.back();
        const size_t depth=current_layout.size();
        if (depth==total_parts) {
            Json validation=exact_validate_layout(current_layout);
            if (validation.at("passed").b()) {
                stats.found=true;
                found_layout=current_layout;
                found_validation=move(validation);
                break;
            }
            ++stats.verification_failures;
            ++depth_stats[depth].verification_failures;
            pop_state();
            continue;
        }
        if (!frame.state_counted) {
            frame.state_counted=true;
            ++stats.states;
            ++depth_stats[depth].states;
            stats.max_depth=max(stats.max_depth,depth);
        }
        if (!frame.has_active) {
            if (!frame.prefetch_done) {
                prefetch_frame_types(frame);
                if (stats.timed_out) break;
            }
            if (dynamic_branch_order && !frame.branch_order_ready)
                build_dynamic_branch_order(frame);
            if (!start_next_type(frame)) {pop_state();continue;}
            continue;
        }
        if (frame.async_running && frame.next>=frame.candidates.size()) {
            join_frame_async(frame);
            if (stats.timed_out) break;
            continue;
        }
        if (frame.next<frame.candidates.size()) {
            if (max_candidate_trials_per_type && frame.trials>=max_candidate_trials_per_type) {
                ++stats.trial_caps_hit;
                ++type_stats[frame.active_type].trial_caps_hit;
                finish_active_branch(frame,"candidate_trial_cap");
                continue;
            }
            Tile candidate=move(frame.candidates[frame.next++]);
            ++frame.trials;
            ++stats.candidate_trials;
            ++depth_stats[depth].candidate_trials;
            ++type_stats[frame.active_type].candidate_trials;
            const size_t placed_type=frame.active_type;
            // Overlap the next candidate batch for this parent state with the
            // child subtree search.  Must be started before current_layout is
            // mutated because the worker enumerates against the parent state.
            start_frame_async(frame);
            current_layout.push_back(move(candidate));
            --remaining[placed_type];
            note_best(current_layout);
            stats.max_depth=max(stats.max_depth,current_layout.size());
            Frame child;
            child.depth=current_layout.size();
            frames.push_back(move(child));
            continue;
        }
        if (frame.producer.finished) {
            finish_active_branch(frame,frame.any_candidates ? "candidate_domain_exhausted" : "no_candidates_finished");
            continue;
        }
        if (max_candidate_trials_per_type && frame.trials>=max_candidate_trials_per_type) {
            ++stats.trial_caps_hit;
            ++type_stats[frame.active_type].trial_caps_hit;
            finish_active_branch(frame,"candidate_trial_cap");
            continue;
        }
        const auto gen_start=chrono::steady_clock::now();
        bool interrupted=false;
        uint64_t batch_matches=0;
        const size_t before=frame.candidates.size();
        const size_t added=append_probe_candidate_batch(
            model,current_layout,frame.active_type,frame.producer,frame.candidates,
            deadline,interrupted,batch_matches,candidate_batch);
        (void)added;
        const double dt=chrono::duration<double>(chrono::steady_clock::now()-gen_start).count();
        frame.generation_sec+=dt;
        stats.candidate_generation_sec+=dt;
        ++frame.batches;
        ++stats.candidate_batches;
        ++depth_stats[depth].candidate_batches;
        ++type_stats[frame.active_type].candidate_batches;
        if (frame.candidates.size()>before) {
            frame.any_candidates=true;
            reorder_untried_candidates(frame);
        }
        if (frame.candidates.size()==before && !frame.producer.finished && !interrupted) {
            ++stats.generation_budget_hits;
            ++type_stats[frame.active_type].generation_budget_hits;
            finish_active_branch(frame,"candidate_generation_stalled");
        }
    }

    join_all_async();
    const double current_run_elapsed=chrono::duration<double>(chrono::steady_clock::now()-started).count();
    accumulated_elapsed_sec+=current_run_elapsed;
    if (stats.found || frames.empty()) {
        std::error_code ec;
        fs::remove(checkpoint_path,ec);
    } else if (stats.timed_out) {
        save_checkpoint();
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;
    const double elapsed=current_run_elapsed;

    if (stats.found) best_layout=found_layout;
    Json result(Json::Object{});
    result["schema"]="face-tiling-hardest-first-branching/v1";
    result["mode"]=dynamic_branch_order
        ? "dynamic_candidate_count_type_branch_dfs"
        : "static_order_type_branch_dfs";
    result["input"]=pb.source_path;
    result["seed_file"]=opts.hardest_first_seed;
    result["seed_parts"]=static_cast<int64_t>(initial_seed_parts);
    result["found"]=stats.found;
    result["timed_out"]=stats.timed_out;
    result["elapsed_sec"]=elapsed;
    result["elapsed_sec_total"]=accumulated_elapsed_sec;
    result["resumed"]=resumed;
    result["resume_file"]=opts.resume;
    result["checkpoint_file"]=checkpoint_path;
    result["total_parts"]=static_cast<int64_t>(total_parts);
    result["best_partial_parts"]=static_cast<int64_t>(stats.best_partial_parts);
    result["seed_initial_parts"]=static_cast<int64_t>(initial_seed_parts);
    auto remaining_json=[&](const Layout& layout) {
        vector<int> counts(pb.parts.size());
        for (size_t t=0;t<counts.size();++t) counts[t]=pb.parts[t].quantity;
        for (const auto& tile : layout) if (tile.type<counts.size()) --counts[tile.type];
        Json out(Json::Object{});
        for (size_t t=0;t<counts.size();++t) if (counts[t]>0)
            out[pb.parts[t].id]=static_cast<int64_t>(counts[t]);
        return out;
    };
    result["best_partial_remaining"]=remaining_json(best_layout);
    result["configuration"]=Json(Json::Object{
        {"total_seconds",total_seconds},
        {"candidate_batch",static_cast<int64_t>(candidate_batch)},
        {"threads_requested",static_cast<int64_t>(cfg.threads)},
        {"parallel_type_workers",static_cast<int64_t>(worker_models.size())},
        {"parallel_type_prefetch","static_order_lookahead_with_worker_local_models"},
        {"max_candidate_trials_per_type",static_cast<int64_t>(max_candidate_trials_per_type)},
        {"phase_policy",honor_phases?"honor_public_fixed_adjustable_order":"dynamic_across_all_remaining_phases"},
        {"branch_order_policy",dynamic_branch_order?"fewest_probed_candidates_then_static":"static_order"},
        {"prefetch_candidate_cap",static_cast<int64_t>(prefetch_candidate_cap)},
        {"require_horizontal_support",model.require_horizontal_support},
        {"single_side_contact_fallback",model.single_side_contact_fallback},
        {"single_side_contact_fallback_min_depth",static_cast<int64_t>(model.single_side_contact_fallback_min_depth)},
        {"critical_z_alignments",model.critical_z_alignments},
        {"candidate_order_seed",static_cast<int64_t>(candidate_order_seed)},
        {"forced_type_order",forced_type_order},
        {"static_score",part_difficulty_metric},
        {"static_score_precomputed_once",true},
        {"type_branch_semantics","failed type is pruned only for the current layout; remaining count is unchanged"},
        {"exact_cavity_proof_enabled",false},
        {"candidate_rejection_diagnostics",true}});
    Json order_json(Json::Array{});
    for (size_t type : static_order) {
        const auto& info=static_info[type];
        Json e(Json::Object{});
        e["type_id"]=pb.parts[type].id;
        e["score"]=info.score;
        e["area_ratio"]=info.area_ratio;
        e["concavity"]=info.concavity;
        e["slenderness"]=info.slenderness;
        e["height_ratio"]=info.height_ratio;
        e["volume_ratio"]=info.volume_ratio;
        e["quantity"]=static_cast<int64_t>(pb.parts[type].quantity);
        order_json.push_back(move(e));
    }
    result["static_type_order"]=move(order_json);
    Json ds(Json::Object{});
    for (const auto& [depth,st] : depth_stats) {
        Json d(Json::Object{});
        d["states"]=static_cast<int64_t>(st.states);
        d["type_branch_attempts"]=static_cast<int64_t>(st.type_branch_attempts);
        d["type_branch_prunes"]=static_cast<int64_t>(st.type_branch_prunes);
        d["candidate_trials"]=static_cast<int64_t>(st.candidate_trials);
        d["candidate_batches"]=static_cast<int64_t>(st.candidate_batches);
        d["backtracks"]=static_cast<int64_t>(st.backtracks);
        d["verification_failures"]=static_cast<int64_t>(st.verification_failures);
        ds[to_string(depth)]=move(d);
    }
    Json ts(Json::Object{});
    for (const auto& [type,st] : type_stats) {
        Json t(Json::Object{});
        t["branches"]=static_cast<int64_t>(st.branches);
        t["with_candidates"]=static_cast<int64_t>(st.with_candidates);
        t["no_candidate_finished"]=static_cast<int64_t>(st.no_candidate_finished);
        t["no_candidate_incomplete"]=static_cast<int64_t>(st.no_candidate_incomplete);
        t["candidate_trials"]=static_cast<int64_t>(st.candidate_trials);
        t["subtree_failures"]=static_cast<int64_t>(st.subtree_failures);
        t["trial_caps_hit"]=static_cast<int64_t>(st.trial_caps_hit);
        t["generation_budget_hits"]=static_cast<int64_t>(st.generation_budget_hits);
        t["candidate_batches"]=static_cast<int64_t>(st.candidate_batches);
        t["placement_diagnostics"]=placement_diagnostics_json(st.diagnostics,true);
        ts[pb.parts[type].id]=move(t);
    }
    Json zero_agg(Json::Array{});
    for (const auto& [depth,by_type] : zero_rejections_by_depth_type) {
        for (const auto& [type,diagnostics] : by_type) {
            Json e(Json::Object{});
            e["depth"]=static_cast<int64_t>(depth);
            e["type_id"]=pb.parts[type].id;
            e["zero_probe_count"]=static_cast<int64_t>(zero_probe_count_by_depth_type[depth][type]);
            e["placement_diagnostics"]=placement_diagnostics_json(diagnostics,false);
            zero_agg.push_back(move(e));
        }
    }
    result["statistics"]=Json(Json::Object{
        {"state_expansions",static_cast<int64_t>(stats.states)},
        {"type_branch_attempts",static_cast<int64_t>(stats.type_branch_attempts)},
        {"type_branch_prunes",static_cast<int64_t>(stats.type_branch_prunes)},
        {"branches_with_candidates",static_cast<int64_t>(stats.branches_with_candidates)},
        {"branches_no_candidate_finished",static_cast<int64_t>(stats.branches_no_candidate_finished)},
        {"branches_no_candidate_incomplete",static_cast<int64_t>(stats.branches_no_candidate_incomplete)},
        {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
        {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
        {"subtree_failures",static_cast<int64_t>(stats.subtree_failures)},
        {"backtracks",static_cast<int64_t>(stats.backtracks)},
        {"trial_caps_hit",static_cast<int64_t>(stats.trial_caps_hit)},
        {"generation_budget_hits",static_cast<int64_t>(stats.generation_budget_hits)},
        {"verification_failures",static_cast<int64_t>(stats.verification_failures)},
        {"max_depth",static_cast<int64_t>(stats.max_depth)},
        {"max_backtrack_depth",static_cast<int64_t>(stats.max_backtrack_depth)},
        {"best_partial_parts",static_cast<int64_t>(stats.best_partial_parts)},
        {"candidate_generation_sec",stats.candidate_generation_sec},
        {"async_started",static_cast<int64_t>(stats.async_started)},
        {"async_merged_batches",static_cast<int64_t>(stats.async_merged_batches)},
        {"async_merged_candidates",static_cast<int64_t>(stats.async_merged_candidates)},
        {"async_no_worker",static_cast<int64_t>(stats.async_no_worker)}});
    result["depth_stats"]=move(ds);
    result["type_stats"]=move(ts);
    result["zero_rejections_by_depth_type"]=move(zero_agg);
    result["zero_event_samples"]=move(zero_events);
    result["limitations"]=Json(Json::Array{
        "Heuristic and incomplete: per-type candidate generation/trial budgets may prune a type or state before its true geometric domain is exhausted.",
        "A failed type branch is local to the current layout; the type remains in remaining inventory and is retried in child states.",
        "No exact cavity proof or critical-events global three-line enumeration is used.",
        "Complete layouts are rechecked with exact polygon bounds/collision/support; side contacts are enforced during candidate generation."
    });

    const string result_path=(fs::path(opts.output)/"hardest_first_result.json").string();
    if (stats.found) {
        result["validation"]=found_validation;
        result["layout"]=model.encode(found_layout);
        write_text_atomic((fs::path(opts.output)/"hardest_first_poses.json").string(),
                          json_dump(poses_json(found_layout),2));
        write_probe_scad(model,found_layout,(fs::path(opts.output)/"hardest_first_preview.scad").string());
        result["poses_file"]=(fs::path(opts.output)/"hardest_first_poses.json").string();
    } else {
        result["validation"]=Json(Json::Object{{"passed",false},
            {"reason","no complete verified layout found within this heuristic search budget"}});
        write_text_atomic((fs::path(opts.output)/"hardest_first_best_poses.json").string(),
                          json_dump(poses_json(best_layout),2));
        write_probe_scad(model,best_layout,(fs::path(opts.output)/"hardest_first_best_preview.scad").string());
    }
    write_text_atomic(result_path,json_dump(result,2));
    cout<<"hardest_first_found="<<(stats.found?"yes":"no")
        <<" timed_out="<<(stats.timed_out?"yes":"no")
        <<" seed_parts="<<initial_seed_parts
        <<" placed="<<best_layout.size()
        <<" total="<<total_parts
        <<" states="<<stats.states
        <<" type_branches="<<stats.type_branch_attempts
        <<" candidate_trials="<<stats.candidate_trials
        <<" backtracks="<<stats.backtracks
        <<" max_backtrack_depth="<<stats.max_backtrack_depth
        <<" elapsed_sec="<<elapsed<<"\n";
    cout<<"hardest_first_result="<<result_path<<"\n";
    return 0;
}

// Asynchronous context-switch candidate search.
//
// Design contract:
//   * There is NO per-type wall-clock cutoff that classifies a type as failed.
//   * Candidate generation runs as resumable producer batches in worker threads.
//   * A search context can be suspended at any depth and resumed later.
//   * The scheduler can switch to a candidate produced for an older/deeper
//     context instead of waiting for the subtree it is currently examining.
//   * An unfinished producer is only "waiting"; only producer.finished with an
//     empty candidate queue means a type is truly exhausted at that state.

} // namespace face_tiling
