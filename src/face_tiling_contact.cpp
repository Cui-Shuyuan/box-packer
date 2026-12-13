// Out-of-line implementation of the layered/contact Model.
#include "face_tiling_internal.hpp"

namespace face_tiling {

Poly Model::rotate(const Poly& poly, double c, double s){
        return rotate_poly(poly,c,s);
    }


vector<SideFace> Model::anchor_faces(const Poly& poly, bool fitted) const{
        auto faces=fitted ?
            contact_bands::fitted_faces(poly,nominal_three_contacts ? .35 : min(.35,contact_tol*.175))
            : build_side_faces(poly);
        if (max_anchor_faces && faces.size()>max_anchor_faces) {
            stable_sort(faces.begin(),faces.end(),[](const SideFace& a,const SideFace& b) {
                return len2(a.b-a.a)>len2(b.b-b.a);
            });
            faces.resize(max_anchor_faces);
        }
        return faces;
    }


vector<SideFace> Model::feature_anchor_faces(const Form& form,bool fitted) const{
        if (!use_contour_features || !form.contour_features)
            return anchor_faces(form.poly,fitted);
        {
            lock_guard lock(contour_anchor_cache_mutex);
            auto found=contour_anchor_cache.find(&form);
            if (found!=contour_anchor_cache.end()) {
                contour_anchor_cache_hits.fetch_add(1,memory_order_relaxed);
                return found->second;
            }
        }
        const Poly& poly=form.poly;
        vector<SideFace> faces;
        const double probe_eps=max(1e-6,min(1e-3,min(width,depth)*1e-6));
        auto outward_normal=[&](Vec2 q,Vec2 candidate) {
            Vec2 a=q+candidate*probe_eps;
            Vec2 b=q-candidate*probe_eps;
            const bool outside_a=point_in_poly(a,poly,1e-6)<0;
            const bool outside_b=point_in_poly(b,poly,1e-6)<0;
            if (outside_b && !outside_a) return candidate*-1.0;
            return candidate;
        };
        auto add_face=[&](Vec2 a,Vec2 b,Vec2 normal,double feature_length) {
            double length=len2(b-a);
            if (length<contour_anchor_min_length_mm) return;
            double normal_length=len2(normal);
            if (normal_length<=geometric_epsilon) return;
            normal=normal/normal_length;
            normal=outward_normal((a+b)*.5,normal);
            faces.push_back({normal,a,b,dot2(normal,a),0.0});
            (void)feature_length;
        };
        auto process_feature=[&](const ContourFeature& f) {
            if (!f.candidate_anchor) return;
            if (f.kind==ContourFeature::Kind::Line) {
                add_face(f.p0,f.p1,perp_right(f.p1-f.p0),f.length_mm);
            } else if (f.kind==ContourFeature::Kind::Polyline) {
                for (size_t i=1;i<f.points.size();++i) {
                    Vec2 a=f.points[i-1],b=f.points[i];
                    double length=dist2(a,b);
                    add_face(a,b,perp_right(b-a),length);
                }
            }
            // Arc/circle features are consumed directly by the typed
            // contact backend below.  They must not be expanded into tangent
            // SideFaces here: doing that was the yaw explosion this backend
            // rewrite removes.
        };
        for (const auto& f : form.contour_features->outer) process_feature(f);
        for (const auto& hole : form.contour_features->holes)
            for (const auto& f : hole) process_feature(f);
        // Features are authoritative even if they contain only arcs/circles
        // for this form.  Falling back to raw polygon edges would silently
        // recreate the removed chord/tangent approximation.
        if (faces.empty() && !form.contour_features->present) return anchor_faces(form.poly,fitted);
        contour_anchor_face_builds.fetch_add(1,memory_order_relaxed);
        contour_anchor_faces_emitted.fetch_add(faces.size(),memory_order_relaxed);
        if (max_anchor_faces && faces.size()>max_anchor_faces) {
            stable_sort(faces.begin(),faces.end(),[](const SideFace& a,const SideFace& b) {
                return len2(a.b-a.a)>len2(b.b-b.a);
            });
            faces.resize(max_anchor_faces);
        }
        {
            lock_guard lock(contour_anchor_cache_mutex);
            if (contour_anchor_cache.size()>=4096) contour_anchor_cache.clear();
            contour_anchor_cache.emplace(&form,faces);
        }
        return faces;
    }


shared_ptr<const FeatureContactSet> Model::feature_contact_primitives(const Form& form) const{
        if (!use_contour_features || !form.contour_features) return {};
        {
            lock_guard lock(contour_contact_cache_mutex);
            auto found=contour_contact_cache.find(&form);
            if (found!=contour_contact_cache.end()) return found->second;
        }
        const Poly& poly=form.poly;
        auto set=make_shared<FeatureContactSet>();
        const double probe_eps=max(1e-5,min(0.5,min(width,depth)*1e-5+1e-6));
        auto outward_normal=[&](Vec2 q,Vec2 candidate) {
            Vec2 a=q+candidate*probe_eps;
            Vec2 b=q-candidate*probe_eps;
            const bool outside_a=point_in_poly(a,poly,1e-6)<0;
            const bool outside_b=point_in_poly(b,poly,1e-6)<0;
            if (outside_b && !outside_a) return candidate*-1.0;
            return candidate;
        };
        auto radial_side=[&](const ContourFeature& f,double sweep) {
            int plus_out=0,minus_out=0;
            const double radial_probe=max(1e-4,min(0.5,0.5*f.max_error_mm+1e-4));
            for (double t : {0.2,0.5,0.8}) {
                const double angle=f.start_angle_deg*PI/180.0+sweep*t;
                const Vec2 radial{cos(angle),sin(angle)};
                const Vec2 q=f.center+radial*f.radius;
                const bool plus=point_in_poly(q+radial*radial_probe,poly,1e-6)<0;
                const bool minus=point_in_poly(q-radial*radial_probe,poly,1e-6)<0;
                if (plus&&!minus) ++plus_out;
                else if (minus&&!plus) ++minus_out;
            }
            if (plus_out>minus_out) return 1;
            if (minus_out>plus_out) return -1;
            // Degenerate predicate (for example a fitted arc that is several
            // millimetres from the exact contour).  Traversal orientation is
            // the least surprising fallback, and exact collision remains the
            // final authority.
            return f.ccw ? 1 : -1;
        };
        auto add_line=[&](Vec2 a,Vec2 b) {
            const double length=len2(b-a);
            if (length+geometric_epsilon<contour_anchor_min_length_mm) return;
            Vec2 normal=perp_right(b-a);
            if (len2(normal)<=geometric_epsilon) return;
            normal=normal/len2(normal);
            normal=outward_normal((a+b)*0.5,normal);
            set->primitives.emplace_back(LineContact{a,b,normal,dot2(normal,a),0.0});
            ++set->line_count;
        };
        auto process_feature=[&](const ContourFeature& f) {
            if (!f.candidate_anchor) return;
            if (f.kind==ContourFeature::Kind::Line) {
                add_line(f.p0,f.p1);
                return;
            }
            if (f.kind==ContourFeature::Kind::Polyline) {
                for (size_t i=1;i<f.points.size();++i) add_line(f.points[i-1],f.points[i]);
                return;
            }
            if (f.kind!=ContourFeature::Kind::Arc && f.kind!=ContourFeature::Kind::Circle) return;
            if (!(f.radius>0) || !isfinite(f.radius)) return;
            if (f.radius<contour_arc_candidate_min_radius_mm) return;
            if (f.length_mm<contour_anchor_min_length_mm) return;
            if (f.length_mm<contour_arc_candidate_min_length_mm) return;
            const bool full=f.kind==ContourFeature::Kind::Circle || fabs(f.sweep_deg)>=360.0-1e-6;
            double sweep=full ? 2.0*PI : f.sweep_deg*PI/180.0;
            if (!isfinite(sweep) || fabs(sweep)<=1e-9) return;
            const int side=radial_side(f,sweep);
            if (full) {
                set->primitives.emplace_back(CircleContact{f.center,f.radius,side,f.max_error_mm});
                ++set->circle_count;
            } else {
                const double start=f.start_angle_deg*PI/180.0;
                set->primitives.emplace_back(ArcContact{f.center,f.radius,start,start+sweep,sweep,
                                                        f.ccw,side,f.max_error_mm});
                ++set->arc_count;
            }
        };
        for (const auto& f : form.contour_features->outer) process_feature(f);
        for (const auto& hole : form.contour_features->holes)
            for (const auto& f : hole) process_feature(f);
        contour_typed_anchor_builds.fetch_add(1,memory_order_relaxed);
        contour_typed_anchors_emitted.fetch_add(set->primitives.size(),memory_order_relaxed);
        {
            lock_guard lock(contour_contact_cache_mutex);
            if (contour_contact_cache.size()>=4096) contour_contact_cache.clear();
            contour_contact_cache.emplace(&form,set);
        }
        return set;
    }


vector<ContactPrimitive> Model::local_lateral_contacts(const Form& form) const{
        if (auto typed=feature_contact_primitives(form)) return typed->primitives;
        vector<ContactPrimitive> lateral;
        for (const auto& side : anchor_faces(form.poly,false))
            lateral.emplace_back(LineContact{side.a,side.b,side.normal,side.offset,0.});
        return lateral;
    }


const PreparedContactFaces*Model::prepared_contact_faces(const Tile& tile) const{
        if (!tile.has_profile_pose || tile.type>=shapes.size() ||
            tile.profile_form_index>=shapes[tile.type].size()) return nullptr;
        const auto& prepared=shapes[tile.type][tile.profile_form_index].contact_faces;
        return prepared ? &*prepared : nullptr;
    }


bool Model::accepts_top_contact(const Tile& tile) const{
        const auto* prepared=prepared_contact_faces(tile);
        return prepared ? prepared->top_support : layered;
    }


vector<ContactPrimitive> Model::target_contact_primitives(const Tile& tile) const{
        vector<ContactPrimitive> out;
        if (!use_contour_features || !tile.has_profile_pose ||
            tile.type>=shapes.size() || tile.profile_form_index>=shapes[tile.type].size())
            return out;
        const Form& form=shapes[tile.type][tile.profile_form_index];
        auto local=feature_contact_primitives(form);
        if (!local) return out;
        out.reserve(local->primitives.size());
        for (const auto& contact : local->primitives)
            out.push_back(transform_contact(contact,tile.profile_c,tile.profile_s,tile.profile_origin));
        return out;
    }


Json Model::contact_face_roles() const{
        Json::Array parts;
        const auto xy=[](Vec2 p) {return Json::Array{p.x,p.y};};
        for (size_t type=0;type<shapes.size();++type) {
            Json::Array forms;
            for (size_t fi=0;fi<shapes[type].size();++fi) {
                const Form& form=shapes[type][fi];
                const auto& prepared=*form.contact_faces;
                Json::Array lateral;
                for (size_t index=0;index<prepared.lateral.size();++index) {
                    Json::Object face{{"primitive_index",index},{"contact_id",prepared.lateral_ids[index]}};
                    visit([&](const auto& piece) {
                        using T=decay_t<decltype(piece)>;
                        if constexpr(is_same_v<T,LineContact>) {
                            face["kind"]="line";
                            face["endpoints_mm"]=Json::Array{xy(piece.p0),xy(piece.p1)};
                        } else {
                            face["center_mm"]=xy(piece.center);
                            face["radius_mm"]=piece.radius;
                            if constexpr(is_same_v<T,ArcContact>) {
                                face["kind"]="arc";
                                face["start_deg"]=piece.start_angle*180./PI;
                                face["sweep_deg"]=piece.sweep*180./PI;
                            } else face["kind"]="circle";
                        }
                    },prepared.lateral[index]);
                    lateral.emplace_back(move(face));
                }
                forms.emplace_back(Json::Object{
                    {"form_index",fi},{"height_mm",form.height},
                    {"covers_equivalent_flip",form.covers_equivalent_flip},
                    {"moving_support_face","bottom"},
                    {"placed_support_face",prepared.top_support ? Json("top") : Json(nullptr)},
                    {"moving_and_placed_lateral_faces",move(lateral)}});
            }
            parts.emplace_back(Json::Object{{"type_id",input.parts[type].id},
                {"floor_only",static_cast<bool>(at_floor_only[type])},{"forms",move(forms)}});
        }
        return parts;
    }


vector<SideFace> Model::target_anchor_faces(const Tile& tile,bool fitted) const{
        if (!use_contour_features || !tile.has_profile_pose ||
            tile.type>=shapes.size() || tile.profile_form_index>=shapes[tile.type].size())
            return anchor_faces(tile.poly(),fitted);
        const Form& form=shapes[tile.type][tile.profile_form_index];
        if (!form.contour_features) return anchor_faces(tile.poly(),fitted);
        vector<SideFace> local=feature_anchor_faces(form,false);
        const double c=tile.profile_c,s=tile.profile_s;
        auto turn=[&](Vec2 q) { return Vec2{c*q.x-s*q.y,s*q.x+c*q.y}+tile.profile_origin; };
        for (auto& side : local) {
            side.a=turn(side.a);
            side.b=turn(side.b);
            side.normal={c*side.normal.x-s*side.normal.y,s*side.normal.x+c*side.normal.y};
            side.offset=dot2(side.normal,side.a);
        }
        return local;
    }


const ContourFeature*Model::whole_circle_feature(const Form& form) const{
        if (!use_contour_features || !form.contour_features) return nullptr;
        if (form.contour_features->outer.size()!=1 || !form.poly.holes.empty()) return nullptr;
        for (const auto& hole : form.contour_features->holes)
            if (!hole.empty()) return nullptr;
        const auto& f=form.contour_features->outer.front();
        return f.kind==ContourFeature::Kind::Circle ? &f : nullptr;
    }


void Model::merge_contour_feature_metrics(const Model& other){
        auto add_atomic=[](atomic<uint64_t>& dst,const atomic<uint64_t>& src) {
            dst.fetch_add(src.load(memory_order_relaxed),memory_order_relaxed);
        };
        add_atomic(contour_anchor_face_builds,other.contour_anchor_face_builds);
        add_atomic(contour_anchor_faces_emitted,other.contour_anchor_faces_emitted);
        add_atomic(contour_anchor_cache_hits,other.contour_anchor_cache_hits);
        add_atomic(contour_yaw_candidates,other.contour_yaw_candidates);
        add_atomic(contour_circle_contact_checks,other.contour_circle_contact_checks);
        add_atomic(contour_circle_origins_emitted,other.contour_circle_origins_emitted);
        add_atomic(contour_circle_analytic_passes,other.contour_circle_analytic_passes);
        add_atomic(contour_circle_line_targets_total,other.contour_circle_line_targets_total);
        add_atomic(contour_circle_unique_line_groups_total,other.contour_circle_unique_line_groups_total);
        add_atomic(contour_circle_origin_duplicates,other.contour_circle_origin_duplicates);
        add_atomic(contour_typed_anchor_builds,other.contour_typed_anchor_builds);
        add_atomic(contour_typed_anchors_emitted,other.contour_typed_anchors_emitted);
        add_atomic(contour_typed_matches_considered,other.contour_typed_matches_considered);
        add_atomic(contour_typed_pairs_considered,other.contour_typed_pairs_considered);
        add_atomic(contour_typed_origins_emitted,other.contour_typed_origins_emitted);
        add_atomic(contour_typed_line_arc,other.contour_typed_line_arc);
        add_atomic(contour_typed_arc_line,other.contour_typed_arc_line);
        add_atomic(contour_typed_arc_arc,other.contour_typed_arc_arc);
        add_atomic(contour_typed_circle_line,other.contour_typed_circle_line);
        add_atomic(contour_typed_circle_arc,other.contour_typed_circle_arc);
        add_atomic(contour_typed_circle_circle,other.contour_typed_circle_circle);
        add_atomic(contour_typed_pairs_spatially_rejected,other.contour_typed_pairs_spatially_rejected);
        add_atomic(contour_typed_matches_cavity_rejected,other.contour_typed_matches_cavity_rejected);
        add_atomic(contour_typed_matches_attempted,other.contour_typed_matches_attempted);
        add_atomic(contour_placements_calls,other.contour_placements_calls);
        add_atomic(contour_yaw_lists_built,other.contour_yaw_lists_built);
        add_atomic(contour_yaw_entries_total,other.contour_yaw_entries_total);
        auto update_max_atomic=[](atomic<uint64_t>& dst,const atomic<uint64_t>& src) {
            uint64_t value=src.load(memory_order_relaxed),old=dst.load(memory_order_relaxed);
            while(old<value && !dst.compare_exchange_weak(old,value,memory_order_relaxed)) {}
        };
        update_max_atomic(contour_yaw_entries_max,other.contour_yaw_entries_max);
        add_atomic(contour_typed_blocks,other.contour_typed_blocks);
        add_atomic(contour_typed_constraints_total,other.contour_typed_constraints_total);
        update_max_atomic(contour_typed_constraints_max,other.contour_typed_constraints_max);
        add_atomic(contour_typed_pair_checks_total,other.contour_typed_pair_checks_total);
        update_max_atomic(contour_typed_pair_checks_max,other.contour_typed_pair_checks_max);
        add_atomic(contour_typed_yaws_with_constraints,other.contour_typed_yaws_with_constraints);
        add_atomic(contour_yaw_normal_pairs_raw,other.contour_yaw_normal_pairs_raw);
        add_atomic(contour_typed_arc_arc_normal_rejected,other.contour_typed_arc_arc_normal_rejected);
        add_atomic(contour_typed_match_arc_line,other.contour_typed_match_arc_line);
        add_atomic(contour_typed_match_line_arc,other.contour_typed_match_line_arc);
        add_atomic(contour_typed_match_arc_arc,other.contour_typed_match_arc_arc);
        add_atomic(contour_typed_match_circle_line,other.contour_typed_match_circle_line);
        add_atomic(contour_typed_match_circle_arc,other.contour_typed_match_circle_arc);
        add_atomic(contour_typed_match_circle_circle,other.contour_typed_match_circle_circle);
        add_atomic(contour_typed_blocks_skipped_no_typed,other.contour_typed_blocks_skipped_no_typed);
        add_atomic(contour_typed_contact_relations_examined,other.contour_typed_contact_relations_examined);
        add_atomic(contour_typed_origin_bounds_rejected,other.contour_typed_origin_bounds_rejected);
        add_atomic(contour_yaw_moving_directions_unique_total,other.contour_yaw_moving_directions_unique_total);
        add_atomic(contour_yaw_target_directions_unique_total,other.contour_yaw_target_directions_unique_total);
        add_atomic(contour_target_anchors_buried_filtered,other.contour_target_anchors_buried_filtered);
        add_atomic(contour_typed_targets_buried_filtered,other.contour_typed_targets_buried_filtered);
        add_atomic(contour_yaw_quantized_unique_total,other.contour_yaw_quantized_unique_total);
        add_atomic(contour_yaw_moving_normals_total,other.contour_yaw_moving_normals_total);
        add_atomic(contour_yaw_target_normals_total,other.contour_yaw_target_normals_total);
        update_max_atomic(contour_yaw_normal_count_max,other.contour_yaw_normal_count_max);
    }


Json Model::contour_feature_stats() const{
        size_t forms_with_features=0,feature_count=0;
        size_t arc_features=0,arc_candidate_features=0;
        auto count_feature=[&](const ContourFeature& f) {
            if (f.kind!=ContourFeature::Kind::Arc) return;
            ++arc_features;
            if (f.candidate_anchor &&
                f.radius>=contour_arc_candidate_min_radius_mm &&
                f.length_mm>=contour_arc_candidate_min_length_mm &&
                f.length_mm>=contour_anchor_min_length_mm)
                ++arc_candidate_features;
        };
        for (const auto& type_forms : shapes) for (const auto& form : type_forms) {
            if (!form.contour_features) continue;
            ++forms_with_features;
            feature_count+=form.contour_features->outer.size();
            for (const auto& f : form.contour_features->outer) count_feature(f);
            for (const auto& hole : form.contour_features->holes) {
                feature_count+=hole.size();
                for (const auto& f : hole) count_feature(f);
            }
        }
        const uint64_t placement_calls=contour_placements_calls.load(memory_order_relaxed);
        const uint64_t yaw_lists=contour_yaw_lists_built.load(memory_order_relaxed);
        const uint64_t yaw_entries=contour_yaw_entries_total.load(memory_order_relaxed);
        const uint64_t typed_attempts=contour_typed_matches_attempted.load(memory_order_relaxed);
        const uint64_t typed_pairs=contour_typed_pairs_considered.load(memory_order_relaxed);
        const uint64_t typed_origins=contour_typed_origins_emitted.load(memory_order_relaxed);
        auto per_call=[&](uint64_t value) {
            return placement_calls ? static_cast<double>(value)/static_cast<double>(placement_calls) : 0.0;
        };
        auto per_list=[&](uint64_t value) {
            return yaw_lists ? static_cast<double>(value)/static_cast<double>(yaw_lists) : 0.0;
        };
        return Json(Json::Object{
            {"enabled",use_contour_features},
            {"forms_with_features",static_cast<int64_t>(forms_with_features)},
            {"features_in_forms",static_cast<int64_t>(feature_count)},
            {"arc_features_total",static_cast<int64_t>(arc_features)},
            {"arc_features_candidate_eligible",static_cast<int64_t>(arc_candidate_features)},
            {"anchor_face_batches_built",static_cast<int64_t>(
                contour_anchor_face_builds.load(memory_order_relaxed))},
            {"anchor_faces_emitted",static_cast<int64_t>(
                contour_anchor_faces_emitted.load(memory_order_relaxed))},
            {"anchor_face_cache_hits",static_cast<int64_t>(
                contour_anchor_cache_hits.load(memory_order_relaxed))},
            {"yaw_candidates_considered",static_cast<int64_t>(
                contour_yaw_candidates.load(memory_order_relaxed))},
            {"circle_contact_equations_checked",static_cast<int64_t>(
                contour_circle_contact_checks.load(memory_order_relaxed))},
            {"circle_analytic_passes",static_cast<int64_t>(
                contour_circle_analytic_passes.load(memory_order_relaxed))},
            {"circle_line_targets_total",static_cast<int64_t>(
                contour_circle_line_targets_total.load(memory_order_relaxed))},
            {"circle_unique_line_groups_total",static_cast<int64_t>(
                contour_circle_unique_line_groups_total.load(memory_order_relaxed))},
            {"circle_origin_duplicates_within_pass",static_cast<int64_t>(
                contour_circle_origin_duplicates.load(memory_order_relaxed))},
            {"circle_origins_emitted",static_cast<int64_t>(
                contour_circle_origins_emitted.load(memory_order_relaxed))},
            {"typed_contact_batches_built",static_cast<int64_t>(
                contour_typed_anchor_builds.load(memory_order_relaxed))},
            {"typed_contacts_emitted",static_cast<int64_t>(
                contour_typed_anchors_emitted.load(memory_order_relaxed))},
            {"typed_matches_considered",static_cast<int64_t>(
                contour_typed_matches_considered.load(memory_order_relaxed))},
            {"typed_pairs_considered",static_cast<int64_t>(
                contour_typed_pairs_considered.load(memory_order_relaxed))},
            {"typed_origins_emitted",static_cast<int64_t>(
                contour_typed_origins_emitted.load(memory_order_relaxed))},
            {"typed_line_arc_pairs",static_cast<int64_t>(
                contour_typed_line_arc.load(memory_order_relaxed))},
            {"typed_arc_line_pairs",static_cast<int64_t>(
                contour_typed_arc_line.load(memory_order_relaxed))},
            {"typed_arc_arc_pairs",static_cast<int64_t>(
                contour_typed_arc_arc.load(memory_order_relaxed))},
            {"typed_circle_line_pairs",static_cast<int64_t>(
                contour_typed_circle_line.load(memory_order_relaxed))},
            {"typed_circle_arc_pairs",static_cast<int64_t>(
                contour_typed_circle_arc.load(memory_order_relaxed))},
            {"typed_circle_circle_pairs",static_cast<int64_t>(
                contour_typed_circle_circle.load(memory_order_relaxed))},
            {"typed_pairs_spatially_rejected",static_cast<int64_t>(
                contour_typed_pairs_spatially_rejected.load(memory_order_relaxed))},
            {"typed_matches_cavity_rejected",static_cast<int64_t>(
                contour_typed_matches_cavity_rejected.load(memory_order_relaxed))},
            {"typed_matches_attempted",static_cast<int64_t>(
                contour_typed_matches_attempted.load(memory_order_relaxed))},
            {"placements_calls",static_cast<int64_t>(
                contour_placements_calls.load(memory_order_relaxed))},
            {"yaw_lists_built",static_cast<int64_t>(
                contour_yaw_lists_built.load(memory_order_relaxed))},
            {"yaw_entries_total",static_cast<int64_t>(
                contour_yaw_entries_total.load(memory_order_relaxed))},
            {"yaw_entries_max",static_cast<int64_t>(
                contour_yaw_entries_max.load(memory_order_relaxed))},
            {"typed_blocks",static_cast<int64_t>(
                contour_typed_blocks.load(memory_order_relaxed))},
            {"typed_constraints_total",static_cast<int64_t>(
                contour_typed_constraints_total.load(memory_order_relaxed))},
            {"typed_constraints_max",static_cast<int64_t>(
                contour_typed_constraints_max.load(memory_order_relaxed))},
            {"typed_pair_checks_total",static_cast<int64_t>(
                contour_typed_pair_checks_total.load(memory_order_relaxed))},
            {"typed_pair_checks_max",static_cast<int64_t>(
                contour_typed_pair_checks_max.load(memory_order_relaxed))},
            {"yaw_entries_per_placement_call",per_call(yaw_entries)},
            {"yaw_entries_per_list",per_list(yaw_entries)},
            {"typed_constraint_attempts_per_placement_call",per_call(typed_attempts)},
            {"typed_pair_checks_per_placement_call",per_call(typed_pairs)},
            {"typed_origins_per_placement_call",per_call(typed_origins)},
            {"typed_yaws_with_constraints",static_cast<int64_t>(
                contour_typed_yaws_with_constraints.load(memory_order_relaxed))},
            {"yaw_normal_pairs_raw",static_cast<int64_t>(
                contour_yaw_normal_pairs_raw.load(memory_order_relaxed))},
            {"yaw_quantized_unique_total",static_cast<int64_t>(
                contour_yaw_quantized_unique_total.load(memory_order_relaxed))},
            {"yaw_moving_normals_total",static_cast<int64_t>(
                contour_yaw_moving_normals_total.load(memory_order_relaxed))},
            {"yaw_target_normals_total",static_cast<int64_t>(
                contour_yaw_target_normals_total.load(memory_order_relaxed))},
            {"yaw_normal_count_max",static_cast<int64_t>(
                contour_yaw_normal_count_max.load(memory_order_relaxed))},
            {"typed_arc_arc_normal_rejected",static_cast<int64_t>(
                contour_typed_arc_arc_normal_rejected.load(memory_order_relaxed))},
            {"typed_contact_relations_arc_line",static_cast<int64_t>(
                contour_typed_match_arc_line.load(memory_order_relaxed))},
            {"typed_contact_relations_line_arc",static_cast<int64_t>(
                contour_typed_match_line_arc.load(memory_order_relaxed))},
            {"typed_contact_relations_arc_arc",static_cast<int64_t>(
                contour_typed_match_arc_arc.load(memory_order_relaxed))},
            {"typed_contact_relations_circle_line",static_cast<int64_t>(
                contour_typed_match_circle_line.load(memory_order_relaxed))},
            {"typed_contact_relations_circle_arc",static_cast<int64_t>(
                contour_typed_match_circle_arc.load(memory_order_relaxed))},
            {"typed_contact_relations_circle_circle",static_cast<int64_t>(
                contour_typed_match_circle_circle.load(memory_order_relaxed))},
            {"typed_blocks_skipped_no_typed",static_cast<int64_t>(
                contour_typed_blocks_skipped_no_typed.load(memory_order_relaxed))},
            {"typed_contact_relations_examined",static_cast<int64_t>(
                contour_typed_contact_relations_examined.load(memory_order_relaxed))},
            {"typed_origin_bounds_rejected",static_cast<int64_t>(
                contour_typed_origin_bounds_rejected.load(memory_order_relaxed))},
            {"yaw_moving_directions_unique_total",static_cast<int64_t>(
                contour_yaw_moving_directions_unique_total.load(memory_order_relaxed))},
            {"yaw_target_directions_unique_total",static_cast<int64_t>(
                contour_yaw_target_directions_unique_total.load(memory_order_relaxed))},
            {"target_anchors_buried_filtered",static_cast<int64_t>(
                contour_target_anchors_buried_filtered.load(memory_order_relaxed))},
            {"typed_targets_buried_filtered",static_cast<int64_t>(
                contour_typed_targets_buried_filtered.load(memory_order_relaxed))},
            {"arc_tangent_sampling_used_for_candidates",false},
            {"anchor_min_length_mm",contour_anchor_min_length_mm},
            {"arc_candidate_min_length_mm",contour_arc_candidate_min_length_mm},
            {"arc_candidate_min_radius_mm",contour_arc_candidate_min_radius_mm},
            {"arc_tangent_samples",static_cast<int64_t>(contour_arc_tangent_samples)},
            {"circle_tangent_samples",static_cast<int64_t>(contour_circle_tangent_samples)},
            {"circle_contact_equations",contour_circle_contacts},
            {"collision_geometry","authoritative line/arc CurveProfile; point rings are derived acceleration data"}
        });
    }


bool Model::convex_overlap(const Poly& a, const Poly& b){
        auto separated = [](const Poly& x, const Poly& y) {
            for (size_t i=0; i<x.outer.size(); ++i) {
                Vec2 delta=x.outer[(i+1)%x.outer.size()]-x.outer[i];
                Vec2 axis=perp_left(delta)/len2(delta);
                auto project=[&](const Poly& poly) {
                    double lo=dot2(axis,poly.outer[0]), hi=lo;
                    for (Vec2 p : poly.outer) {
                        double value=dot2(axis,p);
                        lo=min(lo,value); hi=max(hi,value);
                    }
                    return pair{lo,hi};
                };
                auto [lo_x,hi_x]=project(x);
                auto [lo_y,hi_y]=project(y);
                if (min(hi_x,hi_y)-max(lo_x,lo_y)<=geometric_epsilon) return true;
            }
            return false;
        };
        return !separated(a,b) && !separated(b,a);
    }


double Model::shared_area(const Poly& a, const Poly& b){
        // Clip the moving base by each inward half-plane of the convex support.
        vector<Vec2> cut=a.outer;
        for (size_t i=0; i<b.outer.size() && !cut.empty(); ++i) {
            Vec2 origin=b.outer[i], side=b.outer[(i+1)%b.outer.size()]-origin;
            vector<Vec2> next;
            Vec2 prev=cut.back();
            double pv=cross2(side,prev-origin);
            for (Vec2 here : cut) {
                double hv=cross2(side,here-origin);
                if ((pv<0)!=(hv<0)) next.push_back(prev+(here-prev)*(pv/(pv-hv)));
                if (hv>=0) next.push_back(here);
                prev=here; pv=hv;
            }
            cut=move(next);
        }
        return cut.size()<3 ? 0 : abs(signed_area(cut));
    }


bool Model::touches_horizontal_plane(double z,double h,const Tile& placed){
        return abs(z-placed.top())<=geometric_epsilon || abs(z+h-placed.z)<=geometric_epsilon;
    }


bool Model::is_box_type(size_t type) const{
        return input.parts[type].versions.front().shape.kind==ShapeDef::Kind::Box;
    }


double Model::floor_support_area(const Poly& footprint) const{
        return fixed_floor_support.empty() ? poly_area_abs(footprint)
                                           : sweep::shared_area(footprint,fixed_floor_support);
    }


bool Model::fits(const Tile& tile, const Layout& prior, bool require_horizontal_contact,
              WorkerProfile* profile,PlacementDiagnostics* diagnostics,
              bool allow_floating) const{
        ProfileScope fitting(profile,ProfilePhase::fit_bounds);
        if (diagnostics) diagnostics->bump(PlacementRejectReason::FitCall);
        if (is_box_type(tile.type)) {
            const auto& poly=tile.poly();
            bool aligned=poly.outer.size()==4 && poly.holes.empty();
            for (size_t i=0;aligned && i<poly.outer.size();++i) {
                const auto edge=poly.outer[(i+1)%poly.outer.size()]-poly.outer[i];
                aligned=min(abs(edge.x),abs(edge.y))<=geometric_epsilon &&
                        max(abs(edge.x),abs(edge.y))>geometric_epsilon;
            }
            if (!aligned) {
                if (diagnostics) diagnostics->bump(PlacementRejectReason::FitBoxHeading);
                return false;
            }
        }
        if (tile.z < -geometric_epsilon || !height_ok(tile.top())) {
            if (diagnostics) diagnostics->bump(PlacementRejectReason::FitHeight);
            return false;
        }
        if (at_floor_only[tile.type] && abs(tile.z)>=geometric_epsilon) {
            if (diagnostics) diagnostics->bump(PlacementRejectReason::FitFloorOnly);
            return false;
        }
        if (tile.lo.x < -geometric_epsilon || tile.hi.x > width+geometric_epsilon ||
            tile.lo.y < -geometric_epsilon || tile.hi.y > depth+geometric_epsilon) {
            if (diagnostics) diagnostics->bump(PlacementRejectReason::FitBounds);
            return false;
        }
        const bool enforce_horizontal_support=require_horizontal_contact &&
            require_horizontal_support && !allow_floating;
        bool supported=allow_floating ||
            (geometric_packing && !enforce_horizontal_support) ||
            abs(tile.z)<geometric_epsilon;
        if (abs(tile.z)<geometric_epsilon && !fixed_floor_support.empty() &&
            !allow_floating) {
            const double covered=floor_support_area(tile.poly());
            if (covered<=geometric_epsilon || covered+geometric_epsilon<support_ratio*poly_area_abs(tile.poly())) {
                if (diagnostics) diagnostics->bump(PlacementRejectReason::FitInsufficientSupport);
                return false;
            }
        }
        bool saw_horizontal_contact=false;
        bool saw_insufficient_support=false;
        for (const auto& placed : prior) {
            if (min(tile.hi.x,placed.hi.x)-max(tile.lo.x,placed.lo.x)<=geometric_epsilon ||
                min(tile.hi.y,placed.hi.y)-max(tile.lo.y,placed.lo.y)<=geometric_epsilon) continue;
            bool complex=general_outline[tile.type] || general_outline[placed.type];
            if (min(tile.top(),placed.top())-max(tile.z,placed.z)>geometric_epsilon) {
#ifdef PACKER_BENCH_CAPTURE_COLLISION_PAIR
                PACKER_BENCH_CAPTURE_COLLISION_PAIR(tile,placed,complex);
#endif
                ProfileScope collision(profile,ProfilePhase::polygon_collision);
                bool collision_found=false,need_exact=true;
                const bool curved_pair=(tile.poly().curve && tile.poly().curve->has_arcs()) ||
                                       (placed.poly().curve && placed.poly().curve->has_arcs());
                if (complex && polynomial_collision && !curved_pair) {
                    if (auto proof=polynomial_collision_check(tile,placed); proof.has_value()) {
                        collision_found=*proof;
                        need_exact=false;
                    }
                }
                if (need_exact)
                    collision_found=sweep::overlap(tile.poly(),placed.poly());
                if (collision_found) {
                    if (diagnostics) diagnostics->bump(PlacementRejectReason::FitCollision);
                    return false;
                }
            }
            const bool horizontal_contact=enforce_horizontal_support
                ? touches_horizontal_plane(tile.z,tile.height,placed)
                : tile.z>=placed.top()-geometric_epsilon && tile.z-placed.top()<=contact_tol+geometric_epsilon;
            if (!supported && horizontal_contact) {
                saw_horizontal_contact=true;
                ProfileScope horizontal(profile,ProfilePhase::horizontal_overlap);
                const double covered=sweep::shared_area(tile.poly(),placed.poly());
                const bool enough=(!enforce_horizontal_support || covered>geometric_epsilon) &&
                    covered+geometric_epsilon>=support_ratio*poly_area_abs(tile.poly());
                if (enough) supported=true;
                else saw_insufficient_support=true;
            }
        }
        if (!supported) {
            if (diagnostics) diagnostics->bump(saw_horizontal_contact ?
                PlacementRejectReason::FitInsufficientSupport :
                PlacementRejectReason::FitNoHorizontalContact);
            return false;
        }
        if (diagnostics) diagnostics->bump(PlacementRejectReason::FitPass);
        return true;
    }


bool Model::opposite(const SideFace& a, const SideFace& b){
        return dot2(a.normal,b.normal) < 0 && abs(cross2(a.normal,b.normal)) < 1e-9;
    }


double Model::preferred_overlap(const Surface& target) const{
        // Box walls are long physical boundaries spanning the complete allowed
        // height.  Any exact positive overlap with a wall is a real contact;
        // the min_face_overlap_ratio heuristic is only meaningful for two
        // moving parts whose finite faces must support one another.
        return target.wall ? 0.0 : ratio;
    }


bool Model::usable_side_contact(double fraction, const Surface& target) const{
        return fraction>0 && (rank_wide_contacts || fraction+geometric_epsilon>=preferred_overlap(target));
    }


bool Model::may_overlap_vertically(const Surface& target, double z, double height) const{
        double overlap=min(z+height,target.top)-max(z,target.z);
        return overlap>geometric_epsilon &&
               (rank_wide_contacts || overlap+geometric_epsilon>=preferred_overlap(target)*height);
    }


bool Model::probe_point_is_blocked(Vec2 point,size_t owner,double z,double height,
                                const Layout& prior) const{
        for(size_t i=0;i<prior.size();++i) {
            if(i==owner) continue;
            const Tile& other=prior[i];
            if(min(z+height,other.top())-max(z,other.z)<=geometric_epsilon) continue;
            if(point_in_poly(point,other.poly(),1e-9)>0) return true;
        }
        return false;
    }


bool Model::target_point_is_exposed(Vec2 point,Vec2 outward,size_t owner,
                                 double z,double height,const Layout& prior) const{
        // Keep the surface if even a narrow free strip exists in front of it.
        // All probes must be buried before we call the target inaccessible.
        for(double distance : {0.02,0.1,0.25,0.6}) {
            const Vec2 probe=point+outward*distance;
            if(!probe_point_is_blocked(probe,owner,z,height,prior)) return true;
        }
        return false;
    }


bool Model::target_line_is_exposed(const Vec2& a,const Vec2& b,const Vec2& normal,
                                size_t owner,double z,double height,const Layout& prior) const{
        if(owner==numeric_limits<size_t>::max() || prior.empty()) return true;
        const Vec2 edge=b-a;
        for(double t : {0.0,0.2,0.4,0.5,0.6,0.8,1.0}) {
            const Vec2 point=a+edge*t;
            if(target_point_is_exposed(point,normal,owner,z,height,prior)) return true;
        }
        return false;
    }


bool Model::target_primitive_is_exposed(const ContactPrimitive& primitive,size_t owner,
                                     double z,double height,const Layout& prior) const{
        if(owner==numeric_limits<size_t>::max() || prior.empty()) return true;
        return visit([&](const auto& contact) {
            using T=decay_t<decltype(contact)>;
            if constexpr(is_same_v<T,LineContact>) {
                return target_line_is_exposed(contact.p0,contact.p1,contact.normal,
                                              owner,z,height,prior);
            } else if constexpr(is_same_v<T,ArcContact>) {
                const int side=contact.side>=0?1:-1;
                for(double t : {0.0,0.2,0.4,0.5,0.6,0.8,1.0}) {
                    const double angle=contact.start_angle+contact.sweep*t;
                    const Vec2 radial{cos(angle),sin(angle)};
                    const Vec2 outward=radial*static_cast<double>(side);
                    const Vec2 point=contact.center+radial*contact.radius;
                    if(target_point_is_exposed(point,outward,owner,z,height,prior)) return true;
                }
                return false;
            } else {
                const int side=contact.side>=0?1:-1;
                for(double angle : {0.0,0.25*PI,0.5*PI,0.75*PI,PI,1.25*PI,1.5*PI,1.75*PI}) {
                    const Vec2 radial{cos(angle),sin(angle)};
                    const Vec2 outward=radial*static_cast<double>(side);
                    const Vec2 point=contact.center+radial*contact.radius;
                    if(target_point_is_exposed(point,outward,owner,z,height,prior)) return true;
                }
                return false;
            }
        },primitive);
    }


double Model::side_overlap_fraction(const SideFace& moving, const Surface& target, Vec2 offset,
                                 double z, double height, bool fitted) const{
        Vec2 delta=moving.b-moving.a;
        double length=len2(delta);
        Vec2 tangent=delta/length;
        Vec2 start=moving.a+offset;
        double gap=abs(dot2(target.normal,start)-target.physical_wall_offset.value_or(target.offset));
        if (gap>contact_tol+geometric_epsilon) return 0;
        if (fitted) {
            const double end_gap=abs(dot2(target.normal,moving.b+offset)-target.offset);
            if (max(gap,end_gap)+moving.fit_error+target.fit_error>contact_tol+geometric_epsilon)
                return 0;
        }
        double a=dot2(tangent,target.a-start), b=dot2(tangent,target.b-start);
        double overlap=min(length,max(a,b))-max(0.0,min(a,b));
        double side_height=min(z+height,target.top)-max(z,target.z);
        if (overlap<=geometric_epsilon || side_height<=geometric_epsilon) return 0;
        return overlap*side_height/(length*height);
    }


bool Model::clip(Interval& domain, double base, double rate, double lower, double upper){
        if (abs(rate)<geometric_epsilon) return base>=lower-geometric_epsilon && base<=upper+geometric_epsilon;
        auto [lo,hi]=minmax({(lower-base)/rate,(upper-base)/rate});
        domain.first=max(domain.first,lo);
        domain.second=min(domain.second,hi);
        return domain.first<=domain.second+geometric_epsilon;
    }


bool Model::clip_overlap(Interval& domain, const SideFace& side, const Surface& target,
                      const Slide& slide, double z, double height) const{
        double vertical=min(z+height,target.top)-max(z,target.z);
        if (vertical<=geometric_epsilon) return false;
        double length=len2(side.b-side.a);
        double required=rank_wide_contacts ? 2*geometric_epsilon
                                          : preferred_overlap(target)*height*length/vertical;
        if (required>length+geometric_epsilon || required>len2(target.b-target.a)+geometric_epsilon) return false;
        Vec2 tangent=(side.b-side.a)/length;
        Vec2 start=side.a+slide.offset;
        auto [lo,hi]=minmax({dot2(tangent,target.a-start),dot2(tangent,target.b-start)});
        return clip(domain,0,dot2(tangent,slide.direction),lo+required-length,hi-required);
    }


optional<Model::Slide> Model::contact_slide(const Poly& shape, const SideFace& side, const Surface& target,
                                  double z, double height) const{
        double infinity=numeric_limits<double>::infinity();
        Slide slide{side.normal*dot2(side.normal,target.a-side.a),
                    (side.b-side.a)/len2(side.b-side.a),{-infinity,infinity}};
        if (!clip_overlap(slide.range,side,target,slide,z,height)) return nullopt;
        for (Vec2 q : shape.outer) {
            Vec2 point=q+slide.offset;
            if (!clip(slide.range,point.x,slide.direction.x,0,width) ||
                !clip(slide.range,point.y,slide.direction.y,0,depth)) return nullopt;
        }
        return slide;
    }


vector<Model::Interval> Model::collision_free_ranges(const Poly& shape, const Slide& slide,
                                                  double z,double height,const Layout& prior,
                                                  double guard){
        Vec2 lo{numeric_limits<double>::infinity(),numeric_limits<double>::infinity()};
        Vec2 hi{-lo.x,-lo.y};
        const Vec2 normal=perp_left(slide.direction);
        double normal_lo=lo.x,normal_hi=-lo.x;
        for (Vec2 point : shape.outer) {
            const Vec2 base=point+slide.offset;
            const Vec2 a=base+slide.direction*slide.range.first;
            const Vec2 b=base+slide.direction*slide.range.second;
            lo.x=min({lo.x,a.x,b.x}); lo.y=min({lo.y,a.y,b.y});
            hi.x=max({hi.x,a.x,b.x}); hi.y=max({hi.y,a.y,b.y});
            const double across=dot2(normal,base);
            normal_lo=min(normal_lo,across);
            normal_hi=max(normal_hi,across);
        }
        vector<Interval> blocked;
        for (const auto& placed : prior) {
            if (min(z+height,placed.top())-max(z,placed.z)<=geometric_epsilon ||
                lo.x>=placed.hi.x || hi.x<=placed.lo.x || lo.y>=placed.hi.y || hi.y<=placed.lo.y) continue;
            const Vec2 mid=(placed.lo+placed.hi)*.5,half=(placed.hi-placed.lo)*.5;
            const double center=dot2(normal,mid),radius=abs(normal.x)*half.x+abs(normal.y)*half.y;
            if (center+radius<normal_lo-geometric_epsilon || center-radius>normal_hi+geometric_epsilon)
                continue;
            auto hits=curve_geom::collision_intervals_along(
                effective_curve(shape),effective_curve(placed.poly()),
                slide.direction,slide.offset,slide.range.first,slide.range.second);
            for (auto r : hits) {
                // Keep the requested clearance away from the obstacle: the
                // collision interval is shrunk, not expanded.
                if (guard>0.0) { r.lo+=guard; r.hi-=guard; }
                r.lo=max(r.lo,slide.range.first);
                r.hi=min(r.hi,slide.range.second);
                if (r.hi>r.lo+geometric_epsilon) blocked.push_back({r.lo,r.hi});
            }
        }
        vector<Interval> free;
        auto [start,end]=slide.range;
        for (auto [left,right] : sweep::merge(move(blocked),false)) {
            if (right<=start) continue;
            if (left>=end) break;
            if (start < left - geometric_epsilon) free.emplace_back(start,left);
            start=right;
            if (start>end) return free;
        }
        if (end > start + geometric_epsilon) free.emplace_back(start,end);
        return free;
    }


vector<Model::Interval> Model::legal_ranges(const Poly& shape,const Slide& slide,double z,double height,
                                  const Layout& prior) const{
        auto free=collision_free_ranges(shape,slide,z,height,prior);
        if (!require_horizontal_support || z<=geometric_epsilon || free.empty()) return free;
        vector<Interval> supported;
        const double area=support_ratio*poly_area_abs(shape);
        for (const auto& placed : prior) {
            if (z<placed.top()-geometric_epsilon || z-placed.top()>contact_tol+geometric_epsilon ||
                poly_area_abs(placed.poly())+geometric_epsilon<area) continue;
            auto covered=curve_geom::supported_intervals_along(
                effective_curve(shape),effective_curve(placed.poly()),
                slide.direction,slide.offset,slide.range.first,slide.range.second,area);
            for (const auto& r : covered) supported.push_back({r.lo,r.hi});
        }
        auto support=sweep::merge(move(supported),true);
        vector<Interval> result;
        size_t i=0,j=0;
        while (i<free.size() && j<support.size()) {
            double left=max(free[i].first,support[j].first), right=min(free[i].second,support[j].second);
            if (left<=right) result.emplace_back(left,right);
            if (free[i].second<support[j].second) ++i;
            else ++j;
        }
        return result;
    }

} // namespace face_tiling

#include "face/face_localization.hpp"
