#include "face_tiling_internal.hpp"
#include "face_tiling_modes.hpp"

namespace face_tiling {
#include "face/face_parallel.hpp"
#include "face/single_step_layout_index.hpp"
#include "face/face_layout_graph.hpp"
#include "face/face_checkpoint.hpp"

#include "face/face_parallel.hpp"
#include "face/single_step_layout_index.hpp"
#include "face/face_layout_graph.hpp"
#include "face/face_checkpoint.hpp"

int hardest_first_search(Model& model,const Problem& pb,const CliOptions& opts) {
    if (model.lazy_type_order.empty() || model.part_priority.empty())
        throw runtime_error("UNSUPPORTED: --hardest-first requires input search geometric_packing=true "
                            "(or another mode that initializes the persistent candidate cursor)");
    SearchConfig cfg=pb.cfg;
    apply_runtime_overrides(cfg,opts);
    const double total_seconds=opts.time_sec.value_or(cfg.time_budget_sec);
    const size_t top_k=opts.hardest_first_top_k.value_or(4);
    const size_t probe_cap=max<size_t>(1,opts.hardest_first_probe_candidates.value_or(16));
    const size_t continuation_batch=max<size_t>(1,opts.hardest_first_batch.value_or(probe_cap));
    // 0 keeps the prototype's exhaustive append-only frame semantics.  A
    // positive value is an explicitly heuristic anti-plateau safeguard: after
    // that many child trials at one frame, the frame is treated as exhausted
    // and the DFS returns to an earlier state.  No candidates are deleted.
    const size_t max_trials_per_frame=opts.hardest_first_max_trials_per_frame.value_or(0);
    const bool honor_phases=opts.hardest_first_honor_phases;

    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,total_seconds);

    size_t total_parts=0;
    for (const auto& part : pb.parts) total_parts+=static_cast<size_t>(part.quantity);

    struct DepthStat {
        uint64_t selections=0,type_probes=0,zero_states=0,incomplete_states=0;
        uint64_t candidate_trials=0,backtracks=0,candidate_batches=0;
        uint64_t verification_failures=0;
    };
    struct TypeStat {
        uint64_t probes=0,with_candidates=0,zero_finished=0,incomplete=0;
        uint64_t cap_hits=0,selected=0;
        uint64_t min_candidates=numeric_limits<uint64_t>::max();
        PlacementDiagnostics diagnostics;
    };
    struct SearchStats {
        uint64_t selections=0,type_probes=0,zero_type_evals=0;
        uint64_t incomplete_selection_backtracks=0;
        uint64_t candidate_trials=0,candidate_batches=0,backtracks=0;
        uint64_t selected_types=0,frames_created=1;
        uint64_t candidate_cap_hits=0,verification_failures=0,frame_trial_caps_hit=0;
        size_t max_depth=0,best_partial_parts=0;
        double probe_wall_sec=0,candidate_continuation_wall_sec=0;
    } stats;
    map<size_t,DepthStat> depth_stats;
    map<size_t,TypeStat> type_stats;
    Json zero_events(Json::Array{});
    // Aggregated for every finished-zero probe, independent of the capped
    // illustrative sample list above.  This is what makes late-depth failure
    // reasons visible even after the first 512 zero events.
    map<size_t,map<size_t,PlacementDiagnostics>> zero_rejections_by_depth_type;
    map<size_t,map<size_t,uint64_t>> zero_probe_count_by_depth_type;
    vector<Layout> best_history;
    auto note_best=[&](const Layout& layout) {
        if (layout.size()<stats.best_partial_parts) return;
        if (layout.size()>stats.best_partial_parts) {
            stats.best_partial_parts=layout.size();
            best_history.clear();
        }
        if (best_history.size()<4) best_history.push_back(layout);
        else best_history.back()=layout;
    };

    auto remaining_counts=[&](const Layout& layout) {
        vector<int> remaining(pb.parts.size());
        for (size_t i=0;i<remaining.size();++i) remaining[i]=pb.parts[i].quantity;
        for (const auto& tile : layout)
            if (tile.type<remaining.size()) --remaining[tile.type];
        return remaining;
    };
    auto remaining_type_json=[&](const Layout& layout) {
        auto remaining=remaining_counts(layout);
        Json out(Json::Object{});
        for (size_t t=0;t<remaining.size();++t) if (remaining[t]>0)
            out[pb.parts[t].id]=static_cast<int64_t>(remaining[t]);
        return out;
    };
    auto static_type_less=[&](size_t a,size_t b) {
        const double va=type_volume(model,a),vb=type_volume(model,b);
        if (abs(va-vb)>1e-9) return va>vb;
        // Larger footprint/height breaks ties without becoming the primary
        // dynamic signal.  The actual next-part choice below is candidate-count
        // based, not static-score based.
        auto longest=[&](size_t type) {
            double value=0;
            for (const auto& form : model.shapes[type])
                for (Vec2 q : form.poly.outer)
                    value=max(value,max(q.x,q.y));
            return value;
        };
        const double la=longest(a),lb=longest(b);
        if (abs(la-lb)>1e-9) return la>lb;
        return pb.parts[a].id<pb.parts[b].id;
    };

    // One type probe keeps the same append-only producer cursor and its
    // already-accepted candidates.  It stops early only at probe_cap; if there
    // are zero candidates it keeps scanning until enumeration finishes or the
    // per-type wall budget is exhausted.
    struct ProbeResult {
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        bool cap_hit=false;
        bool incomplete=false;
        bool interrupted=false;
        uint64_t batches=0,matches=0;
        double elapsed_sec=0;
        PlacementDiagnostics diagnostics;
    };
    // The active DFS state.  Probes and frame continuations all use this exact
    // layout so a persisted cursor is always resumed against its original state.
    Layout current_layout;
    auto probe_type=[&](size_t type,size_t depth) {
        ProbeResult out;
        out.type=type;
        const auto probe_started=chrono::steady_clock::now();
        while (true) {
            if (out.candidates.size()>=probe_cap) {out.cap_hit=true;break;}
            if (out.producer.finished) break;
            const auto now=chrono::steady_clock::now();
            if (now>=deadline) {out.incomplete=true;break;}
            bool interrupted=false;
            uint64_t batch_matches=0;
            const size_t before=out.candidates.size();
            const size_t cap_left=probe_cap-before;
            const size_t added=append_probe_candidate_batch(
                model,current_layout,type,out.producer,out.candidates,deadline,
                interrupted,batch_matches,cap_left);
            ++out.batches;
            stats.probe_wall_sec+=chrono::duration<double>(
                chrono::steady_clock::now()-now).count();
            out.interrupted|=interrupted;
            out.matches+=batch_matches;
            if (out.candidates.size()>=probe_cap) {out.cap_hit=true;break;}
            if (out.producer.finished) break;
            if (added==0 && !interrupted) {
                // No accepted candidate and no resumable progress in this call.
                // Do not spin; classify the probe as incomplete.
                out.incomplete=true;
                break;
            }
        }
        model.probe_target_type.reset();
        out.elapsed_sec=chrono::duration<double>(
            chrono::steady_clock::now()-probe_started).count();
        auto& ts=type_stats[type];
        ++ts.probes;
        out.diagnostics=out.producer.diagnostics;
        ts.diagnostics.merge(out.diagnostics);
        if (!out.candidates.empty()) {
            ++ts.with_candidates;
            ts.min_candidates=min<uint64_t>(ts.min_candidates,out.candidates.size());
        } else if (out.producer.finished) {
            ++ts.zero_finished;
        } else {
            ++ts.incomplete;
        }
        if (out.cap_hit) {++ts.cap_hits;++stats.candidate_cap_hits;}
        return out;
    };

    struct SelectionResult {
        bool ok=false,dead=false,timed_out=false;
        size_t type=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        string reason;
        size_t probed_types=0;
    };
    auto choose_next=[&](size_t depth) {
        SelectionResult out;
        ++stats.selections;
        ++depth_stats[depth].selections;
        struct RemainingType { size_t type; int phase; };
        vector<RemainingType> remaining;
        auto counts=remaining_counts(current_layout);
        int current_phase=3;
        for (size_t t=0;t<counts.size();++t) if (counts[t]>0)
            current_phase=min(current_phase,pb.parts[t].phase);
        for (size_t t=0;t<counts.size();++t) {
            if (counts[t]<=0) continue;
            if (honor_phases && pb.parts[t].phase!=current_phase) continue;
            remaining.push_back({t,pb.parts[t].phase});
        }
        if (remaining.empty()) {
            out.dead=true;
            out.reason="all_remaining_empty";
            return out;
        }
        stable_sort(remaining.begin(),remaining.end(),[&](const RemainingType&a,const RemainingType&b) {
            return static_type_less(a.type,b.type);
        });
        size_t start=0;
        struct CandidateProbe { ProbeResult probe; size_t static_index=0; };
        vector<CandidateProbe> truncated_positive;
        auto select_min=[&](vector<CandidateProbe>& candidates,const string& reason) {
            size_t best=0;
            uint64_t best_count=candidates[0].probe.candidates.size();
            for (size_t i=1;i<candidates.size();++i) {
                const uint64_t count=candidates[i].probe.candidates.size();
                if (count<best_count) {best=i;best_count=count;}
            }
            out.ok=true;
            out.type=candidates[best].probe.type;
            ++type_stats[out.type].selected;
            ++stats.selected_types;
            out.candidates=move(candidates[best].probe.candidates);
            out.producer=move(candidates[best].probe.producer);
            out.reason=reason;
        };
        while (start<remaining.size()) {
            if (chrono::steady_clock::now()>=deadline) {
                out.timed_out=true;
                out.reason="deadline_during_type_selection";
                return out;
            }
            const size_t batch=top_k==0 ? remaining.size() : min(remaining.size(),start+top_k);
            vector<CandidateProbe> exact_positive;
            size_t finished_zero_probes=0;
            size_t incomplete_probes=0;
            for (size_t i=start;i<batch;++i) {
                if (chrono::steady_clock::now()>=deadline) {
                    out.timed_out=true;
                    out.reason="deadline_during_type_probe";
                    return out;
                }
                ProbeResult pr=probe_type(remaining[i].type,depth);
                ++out.probed_types;
                ++stats.type_probes;
                ++depth_stats[depth].type_probes;
                if (pr.producer.finished && pr.candidates.empty()) {
                    // This item is zero at the current state, but another
                    // remaining item may be the correct next variable (and may
                    // create the support/contact that this item needs).  Only
                    // select among nonzero domains; a whole-state backtrack
                    // happens when no probed type supplies a nonzero domain.
                    ++finished_zero_probes;
                    ++stats.zero_type_evals;
                    ++depth_stats[depth].zero_states;
                    zero_rejections_by_depth_type[depth][pr.type].merge(pr.diagnostics);
                    ++zero_probe_count_by_depth_type[depth][pr.type];
                    if (zero_events.a().size()<512) {
                        Json ev(Json::Object{});
                        ev["depth"]=static_cast<int64_t>(depth);
                        ev["type_id"]=pb.parts[pr.type].id;
                        ev["batches"]=static_cast<int64_t>(pr.batches);
                        ev["matches"]=static_cast<int64_t>(pr.matches);
                        ev["elapsed_sec"]=pr.elapsed_sec;
                        ev["kind"]="finished_zero";
                        ev["placement_diagnostics"]=placement_diagnostics_json(pr.diagnostics,true);
                        zero_events.push_back(move(ev));
                    }
                    continue;
                }
                if (!pr.candidates.empty()) {
                    // A truncated domain count is only a lower bound.  Prefer
                    // a fully enumerated finite domain as the MRV signal; this
                    // prevents "cap=8" from masquerading as an exact count and
                    // selecting a part with thousands of poses.
                    if (pr.producer.finished) exact_positive.push_back({move(pr),i});
                    else truncated_positive.push_back({move(pr),i});
                } else if (pr.incomplete) ++incomplete_probes;
            }
            if (!exact_positive.empty()) {
                select_min(exact_positive,"selected_min_exact_nonzero_candidates");
                return out;
            }
            if (incomplete_probes) ++stats.incomplete_selection_backtracks;
            start=batch;
        }
        if (!truncated_positive.empty()) {
            select_min(truncated_positive,"selected_min_truncated_nonzero_candidates");
            return out;
        }
        out.dead=true;
        out.reason="no_nonzero_candidate_from_remaining_shortlist";
        ++depth_stats[depth].incomplete_states;
        return out;
    };

    auto exact_validate_layout=[&](const Layout& layout) {
        Json v(Json::Object{});
        bool ok=true;
        string reason;
        auto remaining=remaining_counts(layout);
        for (size_t t=0;t<remaining.size();++t) {
            if (remaining[t]>0) {ok=false;reason="missing type "+pb.parts[t].id;break;}
            if (remaining[t]<0) {ok=false;reason="overused type "+pb.parts[t].id;break;}
        }
        Layout prior;
        if (ok) {
            prior.reserve(layout.size());
            for (size_t i=0;i<layout.size();++i) {
                const Tile& tile=layout[i];
                // Model::fits() is the exact final geometry check: bounds,
                // height, square-group constraints, support contact against
                // earlier parts and exact polygon collision are all rechecked.
                if (!model.fits(tile,prior,true)) {
                    ok=false;
                    reason="exact polygon/bounds/support verification failed at placement "+to_string(i+1)+
                           " ("+pb.parts[tile.type].id+")";
                    break;
                }
                prior.push_back(tile);
            }
        }
        v["passed"]=ok;
        v["reason"]=reason;
        v["parts"]=static_cast<int64_t>(layout.size());
        v["exact_polygon_bounds_and_collision_recheck"]=ok;
        v["exact_horizontal_support_recheck"]=ok && model.require_horizontal_support;
        v["horizontal_support_requirement"]=model.require_horizontal_support
            ? "coplanar_prior_top_support_required"
            : "disabled_by_search_config";
        v["side_contact_constraint"]="enforced while generating each candidate from contact equations";
        v["inventory_complete"]=ok;
        v["height_mm"]=layout_height(layout);
        return v;
    };

    struct Frame {
        size_t depth=0;
        bool initialized=false;
        size_t type=0;
        uint64_t trials=0;
        ProbeCandidateProducer producer;
        vector<Tile> candidates;
        size_t next=0;
    };
    vector<Frame> frames;
    frames.emplace_back();
    Layout best_layout;
    Layout found_layout;
    bool found=false,timed_out=false;
    auto next_progress=started+chrono::seconds(15);
    model.probe_ignore_horizontal_support=true;

    while (!frames.empty()) {
        const auto now=chrono::steady_clock::now();
        if (now>=deadline) {timed_out=true;break;}
        if (now>=next_progress) {
            cout<<"hardest_first_progress elapsed_sec="
                <<chrono::duration<double>(now-started).count()
                <<" placed="<<current_layout.size()
                <<" best_partial="<<stats.best_partial_parts
                <<" depth="<<frames.back().depth
                <<" frames="<<frames.size()
                <<" selections="<<stats.selections
                <<" type_probes="<<stats.type_probes
                <<" candidate_trials="<<stats.candidate_trials
                <<" backtracks="<<stats.backtracks
                <<" zero_evals="<<stats.zero_type_evals
                <<" incomplete_selection_backtracks="<<stats.incomplete_selection_backtracks
                <<"\n"<<flush;
            next_progress=now+chrono::seconds(15);
        }
        if (current_layout.size()==total_parts) {
            Json validation=exact_validate_layout(current_layout);
            if (validation.at("passed").b()) {
                found=true;
                found_layout=current_layout;
                note_best(current_layout);
                best_layout=current_layout;
                break;
            }
            ++stats.verification_failures;
            ++depth_stats[frames.back().depth].verification_failures;
            if (depth_stats[frames.back().depth].verification_failures<4)
                cout<<"hardest_first_verification_failed depth="<<frames.back().depth
                    <<" reason="<<validation.at("reason").s()<<"\n"<<flush;
            // Treat an invalid complete layout as a dead branch and continue.
            const size_t depth=frames.back().depth;
            frames.pop_back();
            ++stats.backtracks;
            ++depth_stats[depth].backtracks;
            if (depth>0) current_layout.pop_back();
            continue;
        }
        Frame& frame=frames.back();
        if (!frame.initialized) {
            frame.depth=frames.size()-1;
            SelectionResult selection=choose_next(frame.depth);
            if (selection.timed_out) {timed_out=true;break;}
            if (!selection.ok) {
                // No candidate at this state.  Fail-first backtrack.
                const size_t depth=frame.depth;
                frames.pop_back();
                ++stats.backtracks;
                ++depth_stats[depth].backtracks;
                if (depth>0) current_layout.pop_back();
                continue;
            }
            frame.initialized=true;
            frame.type=selection.type;
            frame.producer=move(selection.producer);
            frame.candidates=move(selection.candidates);
            frame.next=0;
            ++stats.frames_created;
        }
        if (max_trials_per_frame && frame.trials>=max_trials_per_frame) {
            // Explicit anti-plateau heuristic: this frame has already spent its
            // trial budget.  Return to an earlier candidate pose even though
            // the persistent append-only producer is not exhausted.
            ++stats.frame_trial_caps_hit;
            const size_t depth=frame.depth;
            frames.pop_back();
            ++stats.backtracks;
            ++depth_stats[depth].backtracks;
            if (depth>0) current_layout.pop_back();
            continue;
        }
        if (frame.next<frame.candidates.size()) {
            Tile candidate=move(frame.candidates[frame.next++]);
            ++frame.trials;
            current_layout.push_back(move(candidate));
            ++stats.candidate_trials;
            stats.max_depth=max(stats.max_depth,current_layout.size());
            ++depth_stats[frame.depth].candidate_trials;
            note_best(current_layout);
            Frame child;
            child.depth=frame.depth+1;
            frames.push_back(move(child));
            continue;
        }
        // Candidate list is temporarily exhausted.  Continue the persistent
        // producer rather than declaring the frame dead.  It is dead only when
        // its cursor reports finished.
        if (!frame.producer.finished) {
            const auto batch_started=chrono::steady_clock::now();
            if (batch_started>=deadline) {timed_out=true;break;}
            bool interrupted=false;
            uint64_t batch_matches=0;
            const size_t before=frame.candidates.size();
            const size_t added=append_probe_candidate_batch(
                model,current_layout,frame.type,frame.producer,frame.candidates,
                deadline,interrupted,batch_matches,continuation_batch);
            ++stats.candidate_batches;
            ++depth_stats[frame.depth].candidate_batches;
            stats.candidate_continuation_wall_sec+=chrono::duration<double>(
                chrono::steady_clock::now()-batch_started).count();
            (void)added;
            (void)interrupted;
            if (frame.candidates.size()==before && !frame.producer.finished) {
                // If the producer paused without accepting anything, the next
                // loop iteration resumes from its persisted cursor.  Deadline
                // is checked at the top.
                continue;
            }
            continue;
        }
        const size_t depth=frame.depth;
        frames.pop_back();
        ++stats.backtracks;
        ++depth_stats[depth].backtracks;
        if (depth>0) current_layout.pop_back();
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;

    if (!found && !best_history.empty()) best_layout=best_history.back();
    if (!found && best_layout.empty() && !current_layout.empty()) best_layout=current_layout;
    const double elapsed=chrono::duration<double>(chrono::steady_clock::now()-started).count();

    Json result(Json::Object{});
    result["schema"]="face-tiling-hardest-first/v1";
    result["mode"]="from_empty_dynamic_mrv_dfs";
    result["input"]=pb.source_path;
    result["found"]=found;
    result["timed_out"]=timed_out;
    result["elapsed_sec"]=elapsed;
    result["total_parts"]=static_cast<int64_t>(total_parts);
    result["best_partial_parts"]=static_cast<int64_t>(stats.best_partial_parts);
    result["best_partial_remaining"]=remaining_type_json(best_layout);
    result["configuration"]=Json(Json::Object{
        {"total_seconds",total_seconds},
        {"static_top_k",static_cast<int64_t>(top_k)},
        {"probe_candidates_cap",static_cast<int64_t>(probe_cap)},
        {"continuation_batch",static_cast<int64_t>(continuation_batch)},
        {"max_trials_per_frame",static_cast<int64_t>(max_trials_per_frame)},
        {"phase_policy",honor_phases?"honor_public_fixed_adjustable_order":"dynamic_across_all_remaining_phases"},
        {"static_rank","volume_desc_then_longest_polygon_extent"},
        {"candidate_source","existing contact-equation generator with append-only PlacementCursor"},
        {"candidate_rejection_diagnostics",true},
        {"exact_cavity_proof_enabled",false}});
    Json ds(Json::Object{});
    for (const auto& [depth,st] : depth_stats) {
        Json d(Json::Object{});
        d["selections"]=static_cast<int64_t>(st.selections);
        d["type_probes"]=static_cast<int64_t>(st.type_probes);
        d["zero_states"]=static_cast<int64_t>(st.zero_states);
        d["incomplete_states"]=static_cast<int64_t>(st.incomplete_states);
        d["candidate_trials"]=static_cast<int64_t>(st.candidate_trials);
        d["candidate_batches"]=static_cast<int64_t>(st.candidate_batches);
        d["backtracks"]=static_cast<int64_t>(st.backtracks);
        d["verification_failures"]=static_cast<int64_t>(st.verification_failures);
        ds[to_string(depth)]=move(d);
    }
    Json ts(Json::Object{});
    for (const auto& [type,st] : type_stats) {
        Json t(Json::Object{});
        t["probes"]=static_cast<int64_t>(st.probes);
        t["with_candidates"]=static_cast<int64_t>(st.with_candidates);
        t["zero_finished"]=static_cast<int64_t>(st.zero_finished);
        t["incomplete"]=static_cast<int64_t>(st.incomplete);
        t["cap_hits"]=static_cast<int64_t>(st.cap_hits);
        t["selected"]=static_cast<int64_t>(st.selected);
        t["min_candidates_seen"]=static_cast<int64_t>(
            st.min_candidates==numeric_limits<uint64_t>::max()?0:st.min_candidates);
        t["placement_diagnostics"]=placement_diagnostics_json(st.diagnostics,true);
        ts[pb.parts[type].id]=move(t);
    }
    result["statistics"]=Json(Json::Object{
        {"selections",static_cast<int64_t>(stats.selections)},
        {"frames_created",static_cast<int64_t>(stats.frames_created)},
        {"type_probes",static_cast<int64_t>(stats.type_probes)},
        {"zero_type_evals",static_cast<int64_t>(stats.zero_type_evals)},
        {"incomplete_selection_backtracks",static_cast<int64_t>(stats.incomplete_selection_backtracks)},
        {"selected_types",static_cast<int64_t>(stats.selected_types)},
        {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
        {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
        {"candidate_cap_hits",static_cast<int64_t>(stats.candidate_cap_hits)},
        {"backtracks",static_cast<int64_t>(stats.backtracks)},
        {"verification_failures",static_cast<int64_t>(stats.verification_failures)},
        {"frame_trial_caps_hit",static_cast<int64_t>(stats.frame_trial_caps_hit)},
        {"max_depth",static_cast<int64_t>(stats.max_depth)},
        {"best_partial_parts",static_cast<int64_t>(stats.best_partial_parts)},
        {"probe_wall_sec",stats.probe_wall_sec},
        {"candidate_continuation_wall_sec",stats.candidate_continuation_wall_sec}});
    result["depth_stats"]=move(ds);
    Json zero_agg(Json::Array{});
    for (const auto& [depth,by_type] : zero_rejections_by_depth_type) {
        for (const auto& [type,diagnostics] : by_type) {
            Json entry(Json::Object{});
            entry["depth"]=static_cast<int64_t>(depth);
            entry["type_id"]=pb.parts[type].id;
            entry["zero_probe_count"]=static_cast<int64_t>(zero_probe_count_by_depth_type[depth][type]);
            entry["placement_diagnostics"]=placement_diagnostics_json(diagnostics,false);
            zero_agg.push_back(move(entry));
        }
    }
    result["zero_rejections_by_depth_type"]=move(zero_agg);
    result["type_probe_stats"]=move(ts);
    result["zero_event_samples"]=move(zero_events);
    result["best_partial_layout"]=model.encode(best_layout);
    result["limitations"]=Json(Json::Array{
        "Heuristic and incomplete: static top-K shortlist, candidate caps and per-type probe budgets can lose solutions.",
        "A finished-zero candidate probe is used as a fail-first backtrack signal; an unplaced part might in principle be placeable after another part, so this is intentionally not an infeasibility proof.",
        "No exact cavity proof or critical-events global three-line enumeration is used.",
        "Complete layouts are rechecked with exact polygon bounds/collision/support; side-contact conditions are enforced by candidate generation."
    });

    auto poses_json=[&](const Layout& layout) {
        Json poses(Json::Object{});
        poses["schema"]="face-layout-poses/v1";
        Json placements(Json::Array{});
        for (const auto& tile : layout) placements.push_back(probe_tile_json(model,tile));
        poses["placements"]=move(placements);
        return poses;
    };
    const string result_path=(fs::path(opts.output)/"hardest_first_result.json").string();
    if (found) {
        Json validation=exact_validate_layout(found_layout);
        result["validation"]=validation;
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
    cout<<"hardest_first_found="<<(found?"yes":"no")
        <<" timed_out="<<(timed_out?"yes":"no")
        <<" placed="<<(found?found_layout.size():best_layout.size())
        <<" total="<<total_parts
        <<" selections="<<stats.selections
        <<" type_probes="<<stats.type_probes
        <<" candidate_trials="<<stats.candidate_trials
        <<" backtracks="<<stats.backtracks
        <<" zero_evals="<<stats.zero_type_evals
        <<" incomplete_backtracks="<<stats.incomplete_selection_backtracks
        <<" elapsed_sec="<<elapsed<<"\n";
    cout<<"hardest_first_result="<<result_path<<"\n";
    return 0;
}


// ---------------------------------------------------------------------------
// Static-order, type-branch hardest-first DFS.
//
// This is the scheduling model requested for the product prototype:
//   * static difficulty is computed once per type and sorted once;
//   * at each state, remaining types are considered in that cached order;
//   * trying a type is the feasibility check; there is no separate "is the
//     remaining cavity big enough" proof phase;
//   * if type P cannot produce a candidate, or all tested P poses lead to dead
//     subtrees, only the P-as-next branch is pruned.  P stays in the inventory
//     and will be seen again in the child state after another type is placed;
//   * when every type branch at a state fails, only then does the state
//     backtrack.
//
// Candidate generation has per-type generation/trial budgets.  A branch that
// hits a budget is still heuristic, not a proof that P or the state is
// geometrically impossible.

} // namespace face_tiling
