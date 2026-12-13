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


Layout load_partial_seed_layout(const Model& model,const string& path,
                                         vector<int>& remaining,
                                         const string& seed_kind) {
    const Json file=parse_json_file(path);
    if (file.at("schema").s()!="face-layout-poses/v1" || !file.at("placements").is_arr())
        throw runtime_error("INVALID: "+seed_kind+" must be a face-layout-poses/v1 placement list");
    remaining.clear();
    for (const auto& part : model.input.parts) remaining.push_back(part.quantity);
    Layout placed;
    size_t item_index=0;
    for (const auto& row : file.at("placements").a()) {
        ++item_index;
        if (!row.is_obj())
            throw runtime_error("INVALID: "+seed_kind+" item "+to_string(item_index)+" must be an object");
        const string id=row.at("type_id").s();
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end())
            throw runtime_error("INVALID: "+seed_kind+" item "+to_string(item_index)+
                                " references unknown part '"+id+"'");
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        const double form_index=row.at("form_index").n(-1);
        const double degrees=row.at("rotation_deg").n(numeric_limits<double>::quiet_NaN());
        const auto& position=row.at("position_mm");
        const string where=seed_kind+" item "+to_string(item_index)+" ("+id+")";
        if (--remaining[type]<0)
            throw runtime_error("INVALID: "+where+" exceeds inventory quantity");
        if (!(form_index>=0 && form_index<model.shapes[type].size() &&
              floor(form_index)==form_index))
            throw runtime_error("INVALID: "+where+" has an unknown or non-integer form_index");
        if (!isfinite(degrees) || !position.is_arr() || position.a().size()!=3)
            throw runtime_error("INVALID: "+where+" needs finite rotation_deg and position_mm[3]");
        const double missing=numeric_limits<double>::quiet_NaN();
        const Vec2 origin{position[0].n(missing),position[1].n(missing)};
        const double z=position[2].n(missing);
        if (!isfinite(origin.x)||!isfinite(origin.y)||!isfinite(z))
            throw runtime_error("INVALID: "+where+" has a nonfinite coordinate");
        const auto& form=model.shapes[type][static_cast<size_t>(form_index)];
        if (row.has("height_mm")) {
            const double height=row.at("height_mm").n(missing);
            if (!isfinite(height) || abs(height-form.height)>1e-6)
                throw runtime_error("INVALID: "+where+" height_mm does not match the input geometry");
        }
        const double angle=remainder(degrees,360.)*PI/180.;
        Poly rotated=Model::rotate(form.poly,cos(angle),sin(angle));
        Poly world=translate_poly(rotated,origin);
        if (row.has("outer_mm")) {
            const auto& supplied=row.at("outer_mm");
            if (!supplied.is_arr() || supplied.a().size()!=world.outer.size())
                throw runtime_error("INVALID: "+where+" outer_mm does not match the input geometry");
            vector<Vec2> source;
            for (const auto& point : supplied.a()) {
                if (!point.is_arr() || point.a().size()!=2 ||
                    !point[0].is_num() || !point[1].is_num())
                    throw runtime_error("INVALID: "+where+" outer_mm must contain finite XY pairs");
                source.push_back({point[0].n(),point[1].n()});
            }
            for (Vec2 expected : world.outer) {
                bool matched=false;
                for (Vec2 actual : source) {
                    const double tolerance=1e-5*max({1.0,abs(expected.x),abs(expected.y)});
                    if (dist2(expected,actual)<=tolerance*tolerance) {matched=true;break;}
                }
                if (!matched)
                    throw runtime_error("INVALID: "+where+
                        " outer_mm does not match the current fitted geometry");
            }
        }
        Tile tile(type,move(world),z,form.height);
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        // Preserve the source form/yaw/origin so a loaded seed can be written
        // back out as a valid face-layout-poses/v1 file and independently
        // re-verified.  Without this, seed-loaded tiles lose their profile
        // identity even though their world polygon is correct.
        tile.has_profile_pose=true;
        tile.profile_form_index=static_cast<size_t>(form_index);
        tile.profile_c=cos(angle);
        tile.profile_s=sin(angle);
        tile.profile_origin=origin;
        // Seed layouts may be floating: support is a post-pass for complete
        // layouts, not a validity requirement for an arbitrary partial node.
        if (!model.fits(tile,placed,false,nullptr,nullptr,true))
            throw runtime_error("INVALID: "+where+
                " failed exact bounds/collision/orientation validation");
        placed.push_back(move(tile));
    }
    return placed;
}

Json probe_tile_json(const Model& model,const Tile& tile) {
    Json out(Json::Object{});
    out["type_id"]=model.input.parts[tile.type].id;
    out["z_mm"]=tile.z;
    out["height_mm"]=tile.height;
    out["top_mm"]=tile.top();
    out["bbox_mm"]=Json::Array{tile.lo.x,tile.lo.y,tile.hi.x,tile.hi.y};
    if (tile.has_profile_pose) {
        out["form_index"]=static_cast<int64_t>(tile.profile_form_index);
        out["rotation_deg"]=atan2(tile.profile_s,tile.profile_c)*180.0/PI;
        out["position_mm"]=Json::Array{tile.profile_origin.x,tile.profile_origin.y,tile.z};
    }
    Json outer(Json::Array{});
    for (Vec2 point : tile.poly().outer) outer.push_back(Json::Array{point.x,point.y});
    out["outer_mm"]=move(outer);
    Json holes(Json::Array{});
    for (const auto& ring : tile.poly().holes) {
        Json h(Json::Array{});
        for (Vec2 point : ring) h.push_back(Json::Array{point.x,point.y});
        holes.push_back(move(h));
    }
    if (!holes.a().empty()) out["holes_mm"]=move(holes);
    return out;
}

Layout decode_layout_poses_json(const Model& model,const Json& placements,
                                             vector<int>& remaining,const string& where) {
    if (!placements.is_arr()) throw runtime_error("CHECKPOINT: "+where+" must be an array");
    remaining.clear();
    for (const auto& part : model.input.parts) remaining.push_back(part.quantity);
    Layout placed;
    for (const auto& row : placements.a()) {
        const string id=row.at("type_id").s();
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end())
            throw runtime_error("CHECKPOINT: unknown part "+id+" in "+where);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        const double form_index=row.at("form_index").n(-1);
        const double degrees=row.at("rotation_deg").n(numeric_limits<double>::quiet_NaN());
        const auto& position=row.at("position_mm");
        if (--remaining[type]<0 || !(form_index>=0 && form_index<model.shapes[type].size() &&
            floor(form_index)==form_index) || !isfinite(degrees) || !position.is_arr() ||
            position.a().size()!=3)
            throw runtime_error("CHECKPOINT: bad inventory/orientation/position for "+id+
                                " in "+where);
        const double missing=numeric_limits<double>::quiet_NaN();
        const Vec2 origin{position[0].n(missing),position[1].n(missing)};
        const double z=position[2].n(missing);
        if (!isfinite(origin.x)||!isfinite(origin.y)||!isfinite(z))
            throw runtime_error("CHECKPOINT: nonfinite coordinate for "+id+" in "+where);
        const auto& form=model.shapes[type][static_cast<size_t>(form_index)];
        const double angle=remainder(degrees,360.)*PI/180.;
        Poly rotated=Model::rotate(form.poly,cos(angle),sin(angle));
        Poly world=translate_poly(rotated,origin);
        Tile tile(type,move(world),z,form.height);
        tile.exact_key=make_shared<const HashedTileKey>(tile_key(tile,tile.poly()));
        tile.has_profile_pose=true;
        tile.profile_form_index=static_cast<size_t>(form_index);
        tile.profile_c=cos(angle);
        tile.profile_s=sin(angle);
        tile.profile_origin=origin;
        if (!model.fits(tile,placed))
            throw runtime_error("CHECKPOINT: placement failed exact check at item "+
                                to_string(placed.size()+1)+" ("+id+") in "+where);
        placed.push_back(move(tile));
    }
    return placed;
}

double type_volume(const Model& model,size_t type) {
    double best=0;
    for (const auto& form : model.shapes[type])
        best=max(best,poly_area_abs(form.poly)*form.height);
    return best;
}

int probe_seed(Model& model,const CliOptions& opts) {
    vector<int> remaining;
    Layout seed=load_partial_seed_layout(model,opts.probe_seed,remaining,"probe seed");
    const double seconds=opts.time_sec.value_or(model.input.cfg.time_budget_sec);
    const auto deadline=search_deadline_after(chrono::steady_clock::now(),seconds);

    vector<size_t> targets;
    if (!opts.probe_type.empty()) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==opts.probe_type;});
        if (entry==model.input.parts.end())
            throw runtime_error("INVALID: unknown --probe-type "+opts.probe_type);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        if (remaining[type]<=0) throw runtime_error("INVALID: --probe-type is already fully placed in seed");
        targets.push_back(type);
    } else {
        for (size_t type=0;type<remaining.size();++type) if (remaining[type]>0) targets.push_back(type);
        stable_sort(targets.begin(),targets.end(),[&](size_t a,size_t b) {
            const double va=type_volume(model,a),vb=type_volume(model,b);
            if (va!=vb) return va>vb;
            return model.input.parts[a].id<model.input.parts[b].id;
        });
    }

    Json result(Json::Object{});
    result["schema"]="face-tiling-probe/v1";
    result["seed_file"]=opts.probe_seed;
    result["seed_parts"]=static_cast<int64_t>(seed.size());
    result["time_budget_sec"]=seconds;
    result["support_constraint"]="ignored during candidate generation; exact collision and bounds still enforced";
    result["candidates"]=Json(Json::Array{});
    model.probe_ignore_horizontal_support=true;

    for (size_t type : targets) {
        if (chrono::steady_clock::now()>=deadline) break;
        model.probe_target_type=type;
        const auto started=chrono::steady_clock::now();
        bool interrupted=false;
        uint64_t match_count=0;
        auto found=model.placements(seed,match_count,deadline,&interrupted);
        stable_sort(found.begin(),found.end(),[&](const Tile& a,const Tile& b) {
            return tuple{a.z,a.lo.x,a.lo.y,a.hi.x,a.hi.y}<tuple{b.z,b.lo.x,b.lo.y,b.hi.x,b.hi.y};
        });
        Json entry(Json::Object{});
        entry["type_id"]=model.input.parts[type].id;
        entry["remaining_quantity"]=remaining[type];
        entry["match_count"]=static_cast<int64_t>(match_count);
        entry["candidate_count"]=static_cast<int64_t>(found.size());
        entry["interrupted"]=interrupted;
        entry["elapsed_sec"]=chrono::duration<double>(chrono::steady_clock::now()-started).count();
        Json top(Json::Array{});
        const size_t shown=min<size_t>(found.size(),32);
        for (size_t i=0;i<shown;++i) top.push_back(probe_tile_json(model,found[i]));
        entry["top_candidates"]=move(top);
        if (!found.empty()) {
            Layout after=seed;
            after.push_back(found.front());
            entry["layout_after_first_candidate"]=model.encode(after);
            entry["first_candidate"]=probe_tile_json(model,found.front());
        }
        result["candidates"].push_back(move(entry));
    }
    result["timed_out"]=chrono::steady_clock::now()>=deadline;
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;
    const string path=(fs::path(opts.output)/"probe_result.json").string();
    write_text_atomic(path,json_dump(result,2));
    cout<<"probe_seed_parts="<<seed.size()<<"\n";
    for (const auto& entry : result.at("candidates").a())
        cout<<"probe_type="<<entry.at("type_id").s()
            <<" remaining="<<(int64_t)entry.at("remaining_quantity").n()
            <<" candidates="<<(int64_t)entry.at("candidate_count").n()
            <<" elapsed_sec="<<entry.at("elapsed_sec").n()<<"\n";
    cout<<"probe_result="<<path<<"\n";
    return 0;
}


void write_probe_scad(const Model& model,const Layout& layout,const string& path) {
    ostringstream o;
    o<<"// Local layout probe preview. Generated by cavity-packer probe mode.\n";
    o<<"ShowBox = true;\n";
    o<<"if (ShowBox) %color([0.28,0.49,0.64,0.22]) translate([-.7,-.7,-.7]) cube(["
     <<model.width+1.4<<","<<model.depth+1.4<<","
     <<model.input.boxH+0.7<<"]);\n";
    const array<const char*,8> colors={"#ca5c45","#326da2","#db9c30","#459984",
                                      "#805cb1","#e1af62","#79ab49","#a65d8a"};
    for (size_t i=0;i<layout.size();++i) {
        const auto& tile=layout[i];
        Json vertices(Json::Array{}),paths(Json::Array{});
        auto add_ring=[&](const vector<Vec2>& ring) {
            Json indices(Json::Array{});
            for (Vec2 q : ring) {
                indices.push_back(vertices.a().size());
                vertices.push_back(Json::Array{q.x,q.y});
            }
            paths.push_back(move(indices));
        };
        add_ring(tile.poly().outer);
        for (const auto& hole : tile.poly().holes) add_ring(hole);
        o<<"color(\""<<colors[i%colors.size()]<<"\") translate([0,0,"<<tile.z
         <<"]) linear_extrude("<<tile.height<<") polygon("<<json_dump(vertices,0)
         <<","<<json_dump(paths,0)<<");\n";
    }
    write_text_atomic(path,o.str());
}

static vector<Tile> probe_candidates_for_type(Model& model,const Layout& layout,size_t type,
                                              chrono::steady_clock::time_point deadline,
                                              uint64_t& matches,bool& interrupted) {
    model.probe_target_type=type;
    matches=0;
    interrupted=false;
    auto found=model.placements(layout,matches,deadline,&interrupted);
    stable_sort(found.begin(),found.end(),[&](const Tile& a,const Tile& b) {
        return tuple{a.z,a.lo.x,a.lo.y,a.hi.x,a.hi.y}<tuple{b.z,b.lo.x,b.lo.y,b.hi.x,b.hi.y};
    });
    return found;
}


static optional<Layout> try_reinsert_two(Model& model,Layout base,
        const Tile& a,const Tile& b,chrono::steady_clock::time_point deadline,
        size_t max_candidates,Json& detail) {
    array<Tile,2> order{a,b};
    for (int reverse=0;reverse<2 && chrono::steady_clock::now()<deadline;++reverse) {
        const Tile& first=order[reverse];
        const Tile& second=order[1-reverse];
        uint64_t first_matches=0,second_matches=0;
        bool first_interrupted=false,second_interrupted=false;
        auto first_candidates=probe_candidates_for_type(
            model,base,first.type,deadline,first_matches,first_interrupted);
        detail["first_type"]=model.input.parts[first.type].id;
        detail["second_type"]=model.input.parts[second.type].id;
        detail["first_candidate_count"]=static_cast<int64_t>(first_candidates.size());
        detail["first_match_count"]=static_cast<int64_t>(first_matches);
        detail["first_interrupted"]=first_interrupted;
        if (first_candidates.empty()) continue;
        const size_t first_trials=min<size_t>(first_candidates.size(),max_candidates);
        for (size_t fi=0;fi<first_trials && chrono::steady_clock::now()<deadline;++fi) {
            Layout one=base;
            one.push_back(first_candidates[fi]);
            auto second_candidates=probe_candidates_for_type(
                model,one,second.type,deadline,second_matches,second_interrupted);
            detail["second_candidate_count"]=static_cast<int64_t>(second_candidates.size());
            detail["second_match_count"]=static_cast<int64_t>(second_matches);
            detail["second_interrupted"]=second_interrupted;
            if (second_candidates.empty()) continue;
            Layout repaired=one;
            repaired.push_back(second_candidates.front());
            detail["first_placement"]=probe_tile_json(model,first_candidates[fi]);
            detail["second_placement"]=probe_tile_json(model,second_candidates.front());
            return repaired;
        }
    }
    return nullopt;
}



size_t append_probe_candidate_batch(Model& model,const Layout& layout,size_t type,
                                           ProbeCandidateProducer& producer,vector<Tile>& candidates,
                                           chrono::steady_clock::time_point deadline,
                                           bool& interrupted,uint64_t& batch_matches,
                                           size_t max_add,const atomic<bool>* canceled,
                                           bool force_unlimited) {
    if (producer.finished) { interrupted=false; batch_matches=0; return 0; }
    model.probe_target_type=type;
    if (!producer.initialized) {
        producer.cursor=PlacementCursor{};
        producer.cursor.single_type=true;
        producer.cursor.after[0]=model.part_priority[type];
        producer.cursor.at_type_start=true;
        producer.initialized=true;
    }
    const bool saved_batch_by_part=model.batch_by_part;
    const bool saved_lazy_reuse=model.lazy_reuse_workspace;
    const size_t saved_lazy_batch=model.lazy_batch;
    model.batch_by_part=false;
    model.lazy_reuse_workspace=true;
    // A caller-provided cap makes this helper usable for MRV counting: the
    // generator pauses after at most max_add accepted candidates and the
    // persistent cursor can continue later.  max_add=0 keeps the historical
    // unlimited append-only behavior.
    if (max_add) model.lazy_batch=max_add;
    else if (force_unlimited) model.lazy_batch=0;
    interrupted=false;
    batch_matches=0;
    const size_t before=candidates.size();
    auto added=model.placements(layout,batch_matches,deadline,&interrupted,canceled,false,
                                &producer.cursor,nullptr,nullptr,&producer.diagnostics);
    model.batch_by_part=saved_batch_by_part;
    model.lazy_reuse_workspace=saved_lazy_reuse;
    model.lazy_batch=saved_lazy_batch;
    producer.matches+=batch_matches;
    ++producer.batches;
    candidates.insert(candidates.end(),make_move_iterator(added.begin()),make_move_iterator(added.end()));
    if (producer.cursor.finished) producer.finished=true;
    return candidates.size()-before;
}

int probe_repair(Model& model,const CliOptions& opts) {
    vector<int> remaining;
    Layout seed=load_partial_seed_layout(model,opts.probe_seed,remaining,"probe seed");
    vector<size_t> missing;
    for (size_t type=0;type<remaining.size();++type) if (remaining[type]>0) missing.push_back(type);
    if (missing.empty()) throw runtime_error("INVALID: probe seed already contains the full inventory");
    size_t target=missing.front();
    if (!opts.probe_type.empty()) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==opts.probe_type;});
        if (entry==model.input.parts.end()) throw runtime_error("INVALID: unknown --probe-type "+opts.probe_type);
        target=static_cast<size_t>(entry-model.input.parts.begin());
        if (remaining[target]<=0) throw runtime_error("INVALID: --probe-type is already fully placed in seed");
    } else {
        stable_sort(missing.begin(),missing.end(),[&](size_t a,size_t b) {
            const double va=type_volume(model,a),vb=type_volume(model,b);
            if (va!=vb) return va>vb;
            return model.input.parts[a].id<model.input.parts[b].id;
        });
        target=missing.front();
    }
    const double seconds=opts.time_sec.value_or(model.input.cfg.time_budget_sec);
    const auto deadline=search_deadline_after(chrono::steady_clock::now(),seconds);
    model.probe_ignore_horizontal_support=true;
    const string target_id=model.input.parts[target].id;
    uint64_t direct_matches=0;
    bool direct_interrupted=false;
    auto direct=probe_candidates_for_type(model,seed,target,deadline,direct_matches,direct_interrupted);
    Json result(Json::Object{});
    result["schema"]="face-tiling-probe-repair/v1";
    result["seed_file"]=opts.probe_seed;
    result["seed_parts"]=static_cast<int64_t>(seed.size());
    result["target_type"]=target_id;
    result["target_remaining"]=remaining[target];
    result["direct_candidate_count"]=static_cast<int64_t>(direct.size());
    result["direct_match_count"]=static_cast<int64_t>(direct_matches);
    result["direct_interrupted"]=direct_interrupted;
    result["support_constraint"]="ignored during candidate generation; exact collision and bounds left in the model";
    result["release_limit"]=static_cast<int64_t>(opts.probe_release.value_or(0));
    result["attempts"]=Json(Json::Array{});

    // Direct placement into the fixed seed.
    if (!direct.empty()) {
        model.probe_target_type.reset();
        model.probe_ignore_horizontal_support=false;
        Json out=result;
        out["repair_kind"]="direct";
        out["target_placement"]=probe_tile_json(model,direct.front());
        Layout after=seed; after.push_back(direct.front());
        out["layout"]=model.encode(after);
        write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(out,2));
        write_probe_scad(model,after,(fs::path(opts.output)/"probe_preview.scad").string());
        cout<<"probe_repair=direct target="<<target_id<<" candidates="<<direct.size()<<"\n";
        return 0;
    }

    const size_t release_limit=opts.probe_release.value_or(1);
    if (release_limit<1 || release_limit>8) throw runtime_error("INVALID: --probe-release must be in [1,8]");
    if (release_limit>=2) {
        const size_t max_candidates=4;
        uint64_t pair_index=0;
        for (size_t i=0;i<seed.size() && chrono::steady_clock::now()<deadline;++i)
        for (size_t j=i+1;j<seed.size() && chrono::steady_clock::now()<deadline;++j) {
            ++pair_index;
            Layout reduced=seed;
            Tile a=reduced[j]; reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(j));
            Tile b=reduced[i]; reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(i));
            uint64_t target_matches=0;
            bool target_interrupted=false;
            auto target_candidates=probe_candidates_for_type(
                model,reduced,target,deadline,target_matches,target_interrupted);
            if (pair_index%50==0)
                cout<<"probe_pair_scan="<<pair_index<<" released="<<model.input.parts[a.type].id
                    <<"+"<<model.input.parts[b.type].id
                    <<" target_candidates="<<target_candidates.size()<<endl;
            if (target_candidates.empty()) continue;
            const size_t target_trials=min<size_t>(target_candidates.size(),max_candidates);
            for (size_t ti=0;ti<target_trials && chrono::steady_clock::now()<deadline;++ti) {
                Layout with_target=reduced;
                with_target.push_back(target_candidates[ti]);
                Json detail(Json::Object{});
                detail["released_a"]=model.input.parts[a.type].id;
                detail["released_b"]=model.input.parts[b.type].id;
                detail["target_candidate_count"]=static_cast<int64_t>(target_candidates.size());
                detail["target_match_count"]=static_cast<int64_t>(target_matches);
                detail["target_placement"]=probe_tile_json(model,target_candidates[ti]);
                if (auto repaired=try_reinsert_two(model,with_target,a,b,deadline,max_candidates,detail)) {
                    result["repair_kind"]="pair_release_reinsert";
                    result["released_a"]=model.input.parts[a.type].id;
                    result["released_b"]=model.input.parts[b.type].id;
                    result["target_placement"]=probe_tile_json(model,target_candidates[ti]);
                    result["attempts"].push_back(move(detail));
                    result["layout"]=model.encode(*repaired);
                    model.probe_target_type.reset();
                    model.probe_ignore_horizontal_support=false;
                    write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
                    write_probe_scad(model,*repaired,(fs::path(opts.output)/"probe_preview.scad").string());
                    cout<<"probe_repair=pair_release_reinsert target="<<target_id
                        <<" moved="<<model.input.parts[a.type].id
                        <<"+"<<model.input.parts[b.type].id<<"\n";
                    return 0;
                }
                result["attempts"].push_back(move(detail));
            }
        }
        model.probe_target_type.reset();
        model.probe_ignore_horizontal_support=false;
        result["repair_kind"]="none";
        result["timed_out"]=chrono::steady_clock::now()>=deadline;
        result["pair_scan_count"]=static_cast<int64_t>(pair_index);
        write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
        cout<<"probe_repair=none target="<<target_id<<" pair_scan="<<pair_index<<endl;
        return 0;
    }
    // Single-release repair: release one existing placement at a time and ask
    // the contact generator whether the target now has a candidate.  If yes,
    // try to reinsert the released part into the resulting layout.
    for (size_t i=0;i<seed.size() && chrono::steady_clock::now()<deadline;++i) {
        Layout reduced=seed;
        Tile removed=reduced[i];
        reduced.erase(reduced.begin()+static_cast<ptrdiff_t>(i));
        uint64_t target_matches=0;
        bool target_interrupted=false;
        auto target_candidates=probe_candidates_for_type(
            model,reduced,target,deadline,target_matches,target_interrupted);
        Json attempt(Json::Object{});
        attempt["released_index"]=static_cast<int64_t>(i);
        attempt["released_type"]=model.input.parts[removed.type].id;
        attempt["target_match_count"]=static_cast<int64_t>(target_matches);
        attempt["target_interrupted"]=target_interrupted;
        attempt["target_candidate_count"]=static_cast<int64_t>(target_candidates.size());
        if (target_candidates.empty()) {
            result["attempts"].push_back(move(attempt));
            continue;
        }
        const size_t target_trials=min<size_t>(target_candidates.size(),8);
        for (size_t ti=0;ti<target_trials && chrono::steady_clock::now()<deadline;++ti) {
            Layout with_target=reduced;
            with_target.push_back(target_candidates[ti]);
            uint64_t reinsert_matches=0;
            bool reinsert_interrupted=false;
            auto reinserted=probe_candidates_for_type(
                model,with_target,removed.type,deadline,reinsert_matches,reinsert_interrupted);
            attempt["target_trial"]=static_cast<int64_t>(ti);
            attempt["target_placement"]=probe_tile_json(model,target_candidates[ti]);
            attempt["reinsert_match_count"]=static_cast<int64_t>(reinsert_matches);
            attempt["reinsert_interrupted"]=reinsert_interrupted;
            attempt["reinsert_candidate_count"]=static_cast<int64_t>(reinserted.size());
            if (!reinserted.empty()) {
                attempt["released_old_placement"]=probe_tile_json(model,removed);
                attempt["released_new_placement"]=probe_tile_json(model,reinserted.front());
                Layout repaired=with_target;
                repaired.push_back(reinserted.front());
                result["repair_kind"]="single_release_reinsert";
                result["released_index"]=static_cast<int64_t>(i);
                result["released_type"]=model.input.parts[removed.type].id;
                result["target_placement"]=probe_tile_json(model,target_candidates[ti]);
                result["released_new_placement"]=probe_tile_json(model,reinserted.front());
                result["layout"]=model.encode(repaired);
                result["attempts"].push_back(move(attempt));
                model.probe_target_type.reset();
                model.probe_ignore_horizontal_support=false;
                write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
                write_probe_scad(model,repaired,(fs::path(opts.output)/"probe_preview.scad").string());
                cout<<"probe_repair=single_release_reinsert target="<<target_id
                    <<" moved="<<model.input.parts[removed.type].id
                    <<" target_candidates="<<target_candidates.size()
                    <<" reinserted="<<reinserted.size()<<"\n";
                return 0;
            }
        }
        result["attempts"].push_back(move(attempt));
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;
    result["repair_kind"]="none";
    result["timed_out"]=chrono::steady_clock::now()>=deadline;
    write_text_atomic((fs::path(opts.output)/"probe_repair_result.json").string(),json_dump(result,2));
    cout<<"probe_repair=none target="<<target_id<<" attempts="
        <<static_cast<int64_t>(result.at("attempts").a().size())<<"\n";
    return 0;
}


int backtrack_seed_search(Model& model,const CliOptions& opts) {
    vector<int> remaining;
    Layout seed=load_partial_seed_layout(model,opts.backtrack_seed,remaining,"backtrack seed");
    const double total_seconds=opts.time_sec.value_or(model.input.cfg.time_budget_sec);
    const auto started=chrono::steady_clock::now();
    const auto deadline=search_deadline_after(started,total_seconds);

    struct Variable {
        size_t type=0;
        bool released_existing=false;
        string source;
    };
    vector<Variable> variables;
    vector<string> requested_targets=opts.backtrack_targets;
    if (requested_targets.empty()) {
        vector<size_t> missing;
        for (size_t type=0;type<remaining.size();++type) if (remaining[type]>0) missing.push_back(type);
        if (missing.empty()) throw runtime_error("INVALID: backtrack seed already contains full inventory");
        stable_sort(missing.begin(),missing.end(),[&](size_t a,size_t b) {
            const double va=type_volume(model,a),vb=type_volume(model,b);
            if (va!=vb) return va>vb;
            return model.input.parts[a].id<model.input.parts[b].id;
        });
        requested_targets.push_back(model.input.parts[missing.front()].id);
    }
    vector<int> target_planned(remaining.size(),0);
    for (const string& id : requested_targets) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end()) throw runtime_error("INVALID: unknown --backtrack-target "+id);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        if (remaining[type]<=target_planned[type])
            throw runtime_error("INVALID: --backtrack-target quantity exceeded in seed: "+id);
        ++target_planned[type];
        variables.push_back({type,false,"target"});
    }

    Layout base=seed;
    vector<Tile> released;
    for (const string& id : opts.backtrack_release) {
        const auto entry=find_if(model.input.parts.begin(),model.input.parts.end(),
            [&](const auto& part) {return part.id==id;});
        if (entry==model.input.parts.end()) throw runtime_error("INVALID: unknown --backtrack-release "+id);
        const size_t type=static_cast<size_t>(entry-model.input.parts.begin());
        auto pos=find_if(base.begin(),base.end(),[&](const Tile& tile) {return tile.type==type;});
        if (pos==base.end()) throw runtime_error("INVALID: --backtrack-release type not present in seed: "+id);
        released.push_back(*pos);
        base.erase(pos);
        variables.push_back({type,true,"released_existing"});
    }
    if (variables.size()>64) throw runtime_error("INVALID: too many backtrack variables");
    if (released.size()>0) {
        // The released part is no longer in the fixed base. Do not decrement
        // remaining here: it is handled by the candidate generator when the
        // variable is assigned.
    }

    struct SearchStats {
        uint64_t nodes=0, candidate_generation_calls=0, candidate_trials=0;
        uint64_t backtracks=0, candidate_generation_interrupted=0;
        uint64_t candidate_lists_created=0, candidate_frames_created=0;
        uint64_t candidate_frames_exhausted=0, candidate_list_entries=0;
        uint64_t candidate_batches=0;
        size_t max_depth=0, max_candidate_list_size=0;
    } stats;
    Layout current=base;
    Layout best_partial=base;
    bool timed_out=false;
    Json trace(Json::Array{});
    const size_t total_candidate_cap=opts.backtrack_max_candidates.value_or(0);

    // One frame is one choice point.  candidates is append-only and next is
    // the tested-pose cursor.  The producer cursor lets us resume generating
    // more candidates later without discarding any already produced poses.
    struct Frame {
        size_t depth=0;
        vector<Tile> candidates;
        size_t next=0;
        ProbeCandidateProducer producer;
        bool initialized=false;
    };
    vector<Frame> frames;
    frames.emplace_back();
    bool found=false;
    auto next_progress=started+chrono::seconds(15);
    model.probe_ignore_horizontal_support=true;
    while (!frames.empty()) {
        const auto now=chrono::steady_clock::now();
        if (now>=deadline) { timed_out=true; break; }
        if (now>=next_progress) {
            cout<<"backtrack_progress seconds="<<chrono::duration<double>(now-started).count()
                <<" variables="<<variables.size()
                <<" current_parts="<<current.size()
                <<" best_partial_parts="<<best_partial.size()
                <<" frames="<<frames.size()
                <<" candidate_trials="<<stats.candidate_trials
                <<" candidate_batches="<<stats.candidate_batches
                <<" backtracks="<<stats.backtracks
                <<" current_depth="<<(frames.empty()?0:frames.back().depth)
                <<"\n"<<flush;
            next_progress=now+chrono::seconds(15);
        }
        Frame& frame=frames.back();
        if (frame.depth>=variables.size()) { found=true; break; }
        const auto& variable=variables[frame.depth];
        if (!frame.initialized) {
            frame.initialized=true;
            ++stats.nodes;
            ++stats.candidate_frames_created;
            ++stats.candidate_lists_created;
            stats.max_depth=max(stats.max_depth,frame.depth);
        }
        if (frame.next>=frame.candidates.size() && !frame.producer.finished) {
            bool interrupted=false;
            uint64_t batch_matches=0;
            ++stats.candidate_generation_calls;
            ++stats.candidate_batches;
            const size_t before=frame.candidates.size();
            append_probe_candidate_batch(model,current,variable.type,frame.producer,
                                         frame.candidates,deadline,interrupted,batch_matches);
            if (interrupted) ++stats.candidate_generation_interrupted;
            stats.candidate_list_entries=frame.candidates.size();
            stats.max_candidate_list_size=max(stats.max_candidate_list_size,frame.candidates.size());
            Json node(Json::Object{});
            node["depth"]=static_cast<int64_t>(frame.depth);
            node["type_id"]=model.input.parts[variable.type].id;
            node["variable_kind"]=variable.source;
            node["batch_index"]=static_cast<int64_t>(frame.producer.batches);
            node["batch_added"]=static_cast<int64_t>(frame.candidates.size()-before);
            node["candidate_count_so_far"]=static_cast<int64_t>(frame.candidates.size());
            node["match_count"]=static_cast<int64_t>(batch_matches);
            node["interrupted"]=interrupted;
            node["producer_finished"]=frame.producer.finished;
            trace.push_back(node);
            if (total_candidate_cap && frame.candidates.size()>total_candidate_cap) {
                frame.candidates.erase(frame.candidates.begin()+static_cast<ptrdiff_t>(total_candidate_cap),
                                       frame.candidates.end());
            }
        }
        if (frame.next<frame.candidates.size()) {
            Tile candidate=frame.candidates[frame.next++];
            current.push_back(move(candidate));
            ++stats.candidate_trials;
            if (current.size()>best_partial.size()) best_partial=current;
            if (frame.depth+1>=variables.size()) { found=true; break; }
            Frame child;
            child.depth=frame.depth+1;
            frames.push_back(move(child));
            continue;
        }
        if (!frame.producer.finished) continue;  // produce another batch
        ++stats.candidate_frames_exhausted;
        const size_t depth=frame.depth;
        frames.pop_back();
        ++stats.backtracks;
        if (!frames.empty() && depth>0) current.pop_back();
    }
    model.probe_target_type.reset();
    model.probe_ignore_horizontal_support=false;

    Json result(Json::Object{});
    result["schema"]="face-tiling-backtrack/v1";
    result["seed_file"]=opts.backtrack_seed;
    result["seed_parts"]=static_cast<int64_t>(seed.size());
    result["fixed_parts"]=static_cast<int64_t>(base.size());
    result["variables"]=Json(Json::Array{});
    for (const auto& variable : variables) {
        Json v(Json::Object{});
        v["type_id"]=model.input.parts[variable.type].id;
        v["kind"]=variable.source;
        result["variables"].push_back(move(v));
    }
    result["found"]=found;
    result["timed_out"]=timed_out;
    result["elapsed_sec"]=chrono::duration<double>(chrono::steady_clock::now()-started).count();
    result["statistics"]=Json(Json::Object{
        {"nodes",static_cast<int64_t>(stats.nodes)},
        {"candidate_generation_calls",static_cast<int64_t>(stats.candidate_generation_calls)},
        {"candidate_trials",static_cast<int64_t>(stats.candidate_trials)},
        {"backtracks",static_cast<int64_t>(stats.backtracks)},
        {"candidate_generation_interrupted",static_cast<int64_t>(stats.candidate_generation_interrupted)},
        {"candidate_lists_created",static_cast<int64_t>(stats.candidate_lists_created)},
        {"candidate_frames_created",static_cast<int64_t>(stats.candidate_frames_created)},
        {"candidate_frames_exhausted",static_cast<int64_t>(stats.candidate_frames_exhausted)},
        {"candidate_list_entries",static_cast<int64_t>(stats.candidate_list_entries)},
        {"candidate_batches",static_cast<int64_t>(stats.candidate_batches)},
        {"total_candidate_cap",static_cast<int64_t>(total_candidate_cap)},
        {"max_candidate_list_size",static_cast<int64_t>(stats.max_candidate_list_size)},
        {"best_partial_parts",static_cast<int64_t>(best_partial.size())},
        {"max_depth",static_cast<int64_t>(stats.max_depth)}});
    result["search_trace"]=move(trace);
    if (found) {
        result["layout"]=model.encode(current);
        write_probe_scad(model,current,(fs::path(opts.output)/"backtrack_preview.scad").string());
    } else {
        result["best_partial_parts"]=static_cast<int64_t>(best_partial.size());
        result["best_partial_layout"]=model.encode(best_partial);
        write_probe_scad(model,best_partial,(fs::path(opts.output)/"backtrack_best_preview.scad").string());
    }
    write_text_atomic((fs::path(opts.output)/"backtrack_result.json").string(),json_dump(result,2));
    cout<<"backtrack_found="<<(found?"yes":"no")
        <<" seed_parts="<<seed.size()
        <<" fixed_parts="<<base.size()
        <<" variables="<<variables.size()
        <<" nodes="<<stats.nodes
        <<" candidate_trials="<<stats.candidate_trials
        <<" backtracks="<<stats.backtracks
        <<" best_partial_parts="<<best_partial.size()
        <<" elapsed_sec="<<result.at("elapsed_sec").n()<<"\n";
    if (found) {
        for (const auto& v : variables)
            cout<<"backtrack_variable="<<v.source<<":"<<model.input.parts[v.type].id<<"\n";
    }
    return 0;
}

} // namespace face_tiling
