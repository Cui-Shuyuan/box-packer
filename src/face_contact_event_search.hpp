// Included inside Model. Only the nominal single-type cursor uses this backend.
vector<Tile> placements_from_contact_events(const Layout& prior,uint64_t& equations,
        chrono::steady_clock::time_point deadline,bool* interrupted,const atomic<bool>* canceled,
        PlacementCursor& cursor,chrono::steady_clock::time_point slice_end,
        WorkerProfile* profile,PlacementDiagnostics* diagnostics) const {
    vector<Tile> candidates;
    if (cursor.finished) return candidates;
    const auto resume=cursor.positioned ? optional(cursor.after) : nullopt;
    const size_t slot=cursor.after[0];
    const size_t type=lazy_type_order[slot];
    cursor.started=true;
    cursor.at_type_start=false;
    if (use_contact_groups && !cursor.contact_group_workspace)
        cursor.contact_group_workspace=make_shared<contact_groups::Workspace>();
    auto* groups=cursor.contact_group_workspace.get();
    struct ContactWork {
        const Model& model;
        uint64_t proposals=0,blocked=0,fit_checks=0,fit_reuses=0,paths_blocked=0;
        ~ContactWork() {
            model.contact_pose_proposals.fetch_add(proposals,memory_order_relaxed);
            model.contact_pose_screened.fetch_add(blocked,memory_order_relaxed);
            model.contact_pose_fits.fetch_add(fit_checks,memory_order_relaxed);
            model.contact_pose_fit_reuses.fetch_add(fit_reuses,memory_order_relaxed);
            model.contact_path_collision_prunes.fetch_add(paths_blocked,memory_order_relaxed);
        }
    } work{*this};
    set<TileKey> emitted;
    bool worked=false;
    const auto stop=[&] {
        if ((canceled && canceled->load(memory_order_relaxed)) ||
            chrono::steady_clock::now()>=deadline ||
            (worked && chrono::steady_clock::now()>=slice_end)) {
            if (interrupted) *interrupted=true;
            return true;
        }
        return lazy_batch && candidates.size()>=lazy_batch;
    };

    // A fixed feature is identified by its instance and primitive ordinal in
    // this ordered list, including the individual container walls.
    vector<WorldTypedContact> fixed_features;
    vector<size_t> fixed_feature_ids;
    vector<vector<contact_paths::Window>> occupied;
    for (const auto& wall : walls) {
        fixed_feature_ids.push_back(fixed_features.size());
        fixed_features.push_back({LineContact{wall.a,wall.b,wall.normal,
            wall.physical_wall_offset.value_or(wall.offset),0.},wall.z,wall.top});
    }
    for (size_t index=0;index<prior.size();++index) {
        const auto& tile=prior[index];
        auto contacts=target_contact_primitives(tile);
        if (contacts.empty()) {
            for (const auto& side : target_anchor_faces(tile,false))
                contacts.emplace_back(LineContact{side.a,side.b,side.normal,side.offset,0.});
        }
        for (const auto id : contact_groups::feature_ids(contacts))
            fixed_feature_ids.push_back(fixed_features.size()+id);
        for (auto& contact : contacts) {
            const auto [lo,hi]=contact_primitive_bounds(contact);
            fixed_features.push_back({move(contact),tile.z,tile.top(),fixed_features.size(),lo,hi,index});
        }
    }
    if (groups) for (const auto& placed : prior) {
        auto rectangles=cavity_filter::local_rectangles(placed.poly(),false);
        for (auto& box : rectangles) box=box.padded(-cavity_filter::margin);
        erase_if(rectangles,[](const auto& box){return box.empty();});
        occupied.push_back(move(rectangles));
    }

    // Conservative rail prefilter.  Inner rectangles are wholly contained in
    // each real polygon, so an interval proved blocked with them is certainly
    // blocked for the exact polygons.  The test never skips a possibly free
    // translation; it only avoids exact span construction when every point on
    // the requested rail is covered.
    const auto rect_blocked_interval=[](const cavity_filter::Window& forbidden,
                                        const Slide& slide)->optional<Interval> {
        constexpr double guard=2e-6;
        Interval range{slide.range.first,slide.range.second};
        const auto clip_axis=[&](double low,double high,double start,double rate) {
            if (rate==0.) return start>low && start<high;
            double lo=(low-start)/rate,hi=(high-start)/rate;
            if (lo>hi) swap(lo,hi);
            range.first=max(range.first,lo+guard);
            range.second=min(range.second,hi-guard);
            return range.first<=range.second;
        };
        if (!clip_axis(forbidden.lo.x,forbidden.hi.x,slide.offset.x,slide.direction.x) ||
            !clip_axis(forbidden.lo.y,forbidden.hi.y,slide.offset.y,slide.direction.y)) return nullopt;
        return range;
    };
    const auto inner_cover_proves_blocked=[&](const vector<cavity_filter::Window>& moving_cover,
                                              const Slide& slide,double z,double height) {
        if (prior.empty() || moving_cover.empty()) return false;
        inner_cover_slide_checks.fetch_add(1,memory_order_relaxed);
        vector<Interval> blocked;
        blocked.reserve(32);
        for (size_t q=0;q<prior.size();++q) {
            if (min(z+height,prior[q].top())-max(z,prior[q].z)<=geometric_epsilon) continue;
            bool covers_rail=false;
            cavity_filter::visit_forbidden(occupied[q],moving_cover,[&](auto window) {
                const auto banned=rect_blocked_interval(window,slide);
                if (!banned) return false;
                covers_rail=banned->first<=slide.range.first && banned->second>=slide.range.second;
                if (covers_rail) return true;
                blocked.push_back(*banned);
                return false;
            });
            if (covers_rail) {
                inner_cover_slide_prunes.fetch_add(1,memory_order_relaxed);
                return true;
            }
        }
        if (blocked.empty()) return false;
        auto merged=sweep::merge(move(blocked),true);
        for (const auto& [lo,hi] : merged)
            if (lo<=slide.range.first && hi>=slide.range.second) {
                inner_cover_slide_prunes.fetch_add(1,memory_order_relaxed);
                return true;
            }
        return false;
    };

    const auto publish_finished=[&](auto ready) {
        for (auto it=groups->fallbacks.begin();it!=groups->fallbacks.end();) {
            const auto surface=it->first;
            if (!ready(surface.first,surface.second)) {
                ++it;
                continue;
            }
            auto& [key,entry]=it->second;
            if (!groups->resolved_supports.contains(surface)) {
                const auto previous=groups->groups.find(key);
                if (previous==groups->groups.end() || entry.score<previous->second.score)
                    groups->groups.insert_or_assign(move(key),move(entry));
            }
            it=groups->fallbacks.erase(it);
        }
        vector<contact_groups::Representative> ranked;
        for (auto it=groups->groups.begin();it!=groups->groups.end();) {
            if (!ready(get<0>(it->first),get<1>(it->first))) {
                ++it;
                continue;
            }
            ranked.push_back(move(it->second));
            it=groups->groups.erase(it);
        }
        contact_group_count.fetch_add(ranked.size(),memory_order_relaxed);
        stable_sort(ranked.begin(),ranked.end(),[](const auto& a,const auto& b){return a.score<b.score;});
        for (auto& entry : ranked) {
            auto key=tile_key(entry.tile,entry.tile.poly());
            if (!groups->emitted.insert(key).second) continue;
            entry.tile.exact_key=make_shared<const HashedTileKey>(move(key));
            if (get<0>(entry.score)==-1) contact_group_fallbacks.fetch_add(1,memory_order_relaxed);
            candidates.push_back(move(entry.tile));
            contact_event_candidates.fetch_add(1,memory_order_relaxed);
            if (diagnostics) {
                diagnostics->set_form(candidates.back().profile_form_index);
                diagnostics->bump(PlacementRejectReason::CandidateAccepted);
            }
        }
    };

    for (size_t fi=resume ? (*resume)[1] : 0;fi<shapes[type].size();++fi) {
        const auto& form=shapes[type][fi];
        if (groups && form.equivalent_flip) continue;
        const auto unprepared_cover=groups && form.local_cover.empty()
            ? cavity_filter::local_rectangles(form.poly,false) : vector<cavity_filter::Window>{};
        const auto& local_cover=form.local_cover.empty() ? unprepared_cover : form.local_cover;
        const auto fallback_hull=groups && form.support_hull.empty()
            ? convex_hull_vertices(form.poly.outer) : vector<Vec2>{};
        const auto& support_vertices=form.support_hull.empty() ? fallback_hull : form.support_hull;
        map<pair<double,double>,vector<cavity_filter::Window>> rotated_covers;
        const auto cover_at=[&](contact_events::Rotation turn)->const vector<cavity_filter::Window>& {
            auto [entry,fresh]=rotated_covers.try_emplace({turn.c,turn.s});
            if (fresh) entry->second=cavity_filter::rotate_cover(local_cover,turn.c,turn.s);
            return entry->second;
        };
        if (diagnostics) diagnostics->set_form(fi);
        auto typed=feature_contact_primitives(form);
        vector<ContactPrimitive> moving;
        if (typed) moving=typed->primitives;
        else for (const auto& side : anchor_faces(form.poly,false))
            moving.emplace_back(LineContact{side.a,side.b,side.normal,side.offset,0.});

        const auto moving_ids=groups ? contact_groups::feature_ids(moving) : vector<size_t>{};
        vector<Vec2> witnesses,interior_points;
        if (groups) for (const auto& box : local_cover) {
            const auto inner=box.padded(-2*cavity_filter::margin);
            if (inner.empty()) continue;
            const Vec2 center=(inner.lo+inner.hi)*.5;
            if (witnesses.size()<3) witnesses.push_back(center);
            interior_points.push_back(center);
            // Large panels can cross an obstacle far from their centre.
            const Vec2 quarter=(inner.hi-inner.lo)*.25;
            if (interior_points.size()<=16) {
                interior_points.push_back(center-quarter);
                interior_points.push_back(center+quarter);
                interior_points.push_back(center+Vec2{quarter.x,-quarter.y});
                interior_points.push_back(center+Vec2{-quarter.x,quarter.y});
            }
        }
        vector<double> levels{0.};
        for (const auto& tile : prior) {
            if (layered) levels.push_back(tile.top());
            if (!groups && tile.z>=form.height) levels.push_back(tile.z-form.height);
        }
        sort(levels.begin(),levels.end());
        levels.erase(unique(levels.begin(),levels.end()),levels.end());
        for (size_t zi=resume && (*resume)[1]==fi ? (*resume)[2] : 0;zi<levels.size();++zi) {
            const double z=levels[zi];
            auto start=resume && (*resume)[1]==fi && (*resume)[2]==zi
                ? array{(*resume)[3],(*resume)[4],(*resume)[5]} : array<size_t,3>{};
            cursor.positioned=true;
            cursor.after={slot,fi,zi,start[0],start[1],start[2]};
            if (groups) {
                // A support face can no longer acquire new representatives
                // once the cursor has moved past all heights that touch it.
                publish_finished([&](size_t form,size_t support) {
                    const double bottom=support ? prior[support-1].top() : 0.;
                    return form<fi || (form==fi && bottom+2*geometric_epsilon<z);
                });
                if (!candidates.empty()) return candidates;
                if (diagnostics) diagnostics->set_form(fi);
            }
            if ((at_floor_only[type] && z!=0.) || !height_ok(z+form.height)) continue;
            vector<contact_paths::Window> support_bounds;
            const double minimum_support=groups ? support_ratio*poly_area_abs(form.poly) : 0.;
            if (groups && z!=0.) {
                for (const auto& lower : prior)
                    if (abs(z-lower.top())<=geometric_epsilon &&
                        poly_area_abs(lower.poly())+geometric_epsilon>=minimum_support)
                        support_bounds.push_back({lower.lo,lower.hi});
                if (support_bounds.empty()) continue;
            }
            if (stop()) return candidates;

            vector<ContactPrimitive> fixed;
            vector<size_t> fixed_ids;
            for (size_t i=0;i<fixed_features.size();++i) {
                const auto& feature=fixed_features[i];
                if (min(z+form.height,feature.top)-max(z,feature.z)<=geometric_epsilon) continue;
                if (feature.owner!=numeric_limits<size_t>::max() &&
                    !target_primitive_is_exposed(feature.primitive,feature.owner,z,form.height,prior))
                    continue;
                fixed.push_back(feature.primitive);
                fixed_ids.push_back(fixed_feature_ids[i]);
            }
            const contact_events::Catalog catalog(moving,fixed);
            const auto& relations=catalog.relations;
            const size_t n=relations.size();
            vector<contact_paths::Window> blockers;
            if (groups) for (size_t i=0;i<prior.size();++i)
                if (min(z+form.height,prior[i].top())-max(z,prior[i].z)>geometric_epsilon)
                    blockers.insert(blockers.end(),occupied[i].begin(),occupied[i].end());
            const contact_paths::InteriorBlockers interior(blockers,{width,depth});
            // Cache geometry only. The same pose can come from different
            // numbered contacts, which still need independent scoring.
            constexpr size_t fit_cache_limit=4096;
            map<array<double,4>,bool> fit_cache;
            const auto number=[&](const contact_events::Relation& r) -> contact_groups::Number {
                return {moving_ids[r.moving],fixed_ids[r.fixed],
                        catalog.moving[r.moving].side,catalog.fixed[r.fixed].side};
            };
            const auto gap=[&](const contact_events::Relation& r,contact_events::Rotation turn,Vec2 origin) {
                return contact_groups::gap(r,catalog.moving[r.moving],catalog.fixed[r.fixed],turn,origin);
            };
            array<const contact_events::Relation*,3> active{};
            size_t active_count=0;
            optional<size_t> expected_support;
            bool sliding=false;
            bool feasible_pose=false;
            const auto visit_support=[&](const Tile& tile,auto visit) {
                if (z==0.) {
                    visit(0,poly_area_abs(tile.poly()));
                    return;
                }
                const double required=support_ratio*poly_area_abs(tile.poly());
                for (size_t i=0;i<prior.size();++i) {
                    const auto& lower=prior[i];
                    if (abs(z-lower.top())>geometric_epsilon ||
                        (expected_support && *expected_support!=i+1)) continue;
                    const double dx=min(tile.hi.x,lower.hi.x)-max(tile.lo.x,lower.lo.x);
                    const double dy=min(tile.hi.y,lower.hi.y)-max(tile.lo.y,lower.lo.y);
                    if (dx<=0. || dy<=0. || dx*dy+geometric_epsilon<required) continue;
                    const bool complex=general_outline[type] || general_outline[lower.type];
                    const double area=complex ? sweep::shared_area(tile.poly(),lower.poly())
                                              : shared_area(tile.poly(),lower.poly());
                    if (area>geometric_epsilon && area+geometric_epsilon>=required) visit(i+1,area);
                }
            };
            const auto accept=[&](contact_events::Rotation turn,Vec2 origin) {
                ProfileScope pose(profile,ProfilePhase::pose_validation);
                ++work.proposals;
                if (!isfinite(origin.x) || !isfinite(origin.y) ||
                    !isfinite(turn.c) || !isfinite(turn.s)) return;
                if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseAttempt);
                if (groups && interior.blocks_pose(turn,origin,interior_points)) {
                    if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseCavityReject);
                    ++work.blocked;
                    return;
                }
                using contact_groups::contact_epsilon;
                map<contact_groups::Number,double> constraints;
                const auto add_contact=[&](const auto& r,double distance) {
                    auto [entry,fresh]=constraints.try_emplace(number(r),distance);
                    if (!fresh) entry->second=min(entry->second,distance);
                };
                if (groups) for (size_t i=0;i<active_count;++i) {
                    const auto& r=*active[i];
                    const auto distance=gap(r,turn,origin);
                    if (!distance || *distance < -contact_epsilon) return;
                    add_contact(r,max(0.,*distance));
                }
                Poly poly=rotate(form.poly,turn.c,turn.s);
                for (auto& point : poly.outer) point=point+origin;
                for (auto& hole : poly.holes) for (auto& point : hole) point=point+origin;
                Tile tile(type,move(poly),z,form.height);
                tile.has_profile_pose=true;
                tile.profile_form_index=fi;
                tile.profile_c=turn.c;
                tile.profile_s=turn.s;
                tile.profile_origin=origin;
                if (tile.lo.x<-geometric_epsilon || tile.lo.y<-geometric_epsilon ||
                    tile.hi.x>width+geometric_epsilon || tile.hi.y>depth+geometric_epsilon) return;
                if (groups) {
                    const array fit_key{origin.x,origin.y,turn.c,turn.s};
                    const auto known=fit_cache.find(fit_key);
                    bool fits_here;
                    if (known!=fit_cache.end()) {
                        ++work.fit_reuses;
                        fits_here=known->second;
                    } else {
                        ++work.fit_checks;
                        fits_here=fits(tile,prior,true,profile,diagnostics);
                        if (fit_cache.size()<fit_cache_limit) fit_cache.emplace(fit_key,fits_here);
                    }
                    if (!fits_here) return;
                    // Use every real physical touch, independent of which
                    // two or three equations happened to construct the pose.
                    vector<pair<size_t,double>> open_faces;
                    for (const auto& r : relations) {
                        const auto distance=gap(r,turn,origin);
                        if (!distance || *distance < -contact_epsilon) continue;
                        if (*distance<=contact_epsilon) add_contact(r,0.);
                        else open_faces.emplace_back(fixed_ids[r.fixed],*distance);
                    }
                    vector<contact_groups::Number> signature;
                    set<size_t> touching_faces;
                    double largest=0.,total=0.;
                    for (const auto& [id,distance] : constraints) {
                        signature.push_back(id);
                        if (distance<=contact_epsilon) touching_faces.insert(get<1>(id));
                        else {
                            largest=max(largest,distance);
                            total+=distance;
                        }
                    }
                    const auto touching=static_cast<int>(touching_faces.size());
                    if (!touching) return;
                    if (!largest && touching<3) {
                        largest=numeric_limits<double>::infinity();
                        for (const auto& [face,distance] : open_faces)
                            if (!touching_faces.contains(face)) largest=min(largest,distance);
                    }
                    if (isfinite(largest)) tile.third_gap=largest;
                    tile.preferred_side_contacts=touching;
                    visit_support(tile,[&](size_t support,double area) {
                        feasible_pose=true;
                        const contact_groups::Support surface{fi,support};
                        const contact_groups::GroupKey key{fi,support,signature};
                        const contact_groups::Score score{-touching,largest,total,-area};
                        if (sliding) {
                            const auto previous=groups->fallbacks.find(surface);
                            if (previous==groups->fallbacks.end() || score<previous->second.second.score)
                                groups->fallbacks.insert_or_assign(surface,pair{
                                    key,contact_groups::Representative{score,tile}});
                            return;
                        }
                        const auto old=groups->groups.find(key);
                        if (old==groups->groups.end() || score<old->second.score)
                            groups->groups.insert_or_assign(key,contact_groups::Representative{score,tile});
                        if (touching>=2) groups->resolved_supports.insert(surface);
                    });
                    return;
                }
                auto key=tile_key(tile,tile.poly());
                if (emitted.contains(key)) return;
                if (!fits(tile,prior,true,profile,diagnostics)) return;
                emitted.insert(key);
                tile.exact_key=make_shared<const HashedTileKey>(move(key));
                candidates.push_back(move(tile));
                contact_event_candidates.fetch_add(1,memory_order_relaxed);
                if (diagnostics) diagnostics->bump(PlacementRejectReason::CandidateAccepted);
            };
            const bool circle=whole_circle_feature(form)!=nullptr;
            if (start[0]==0) {
                struct AngleScreen {
                    vector<bool> possible;
                    vector<bool> locking;
                    Vec2 origin_lo,origin_hi;
                    optional<Poly> rotated;
                };
                map<pair<double,double>,AngleScreen> screens;
                const auto screen_at=[&](contact_events::Rotation turn) -> AngleScreen& {
                    auto [entry,fresh]=screens.try_emplace({turn.c,turn.s});
                    auto& screen=entry->second;
                    if (!fresh) return screen;
                    screen.possible.resize(n);
                    screen.locking.resize(n);
                    if (circle) fill(screen.locking.begin(),screen.locking.end(),true);
                    else for (const auto& lock : catalog.locks)
                        if (lock.turn.c==turn.c && lock.turn.s==turn.s)
                            screen.locking[lock.relation]=true;
                    Vec2 lo=turn.apply(form.poly.outer.front()),hi=lo;
                    for (const auto point : form.poly.outer) {
                        const auto p=turn.apply(point);
                        lo={min(lo.x,p.x),min(lo.y,p.y)};
                        hi={max(hi.x,p.x),max(hi.y,p.y)};
                    }
                    lo=lo*-1.;
                    hi=Vec2{width,depth}-hi;
                    screen.origin_lo=lo;
                    screen.origin_hi=hi;
                    if (lo.x>hi.x+geometric_epsilon || lo.y>hi.y+geometric_epsilon) return screen;
                    for (size_t k=0;k<n;++k) {
                        const auto& r=relations[k];
                        const auto q=contact_events::locus(r,catalog.moving[r.moving],catalog.fixed[r.fixed],turn);
                        const array<Vec2,4> corners{lo,Vec2{lo.x,hi.y},Vec2{hi.x,lo.y},hi};
                        if (q.kind==ContactLocus::Kind::Line) {
                            auto minimum=numeric_limits<double>::infinity(), maximum=-minimum;
                            for (const auto corner : corners) {
                                const double v=dot2(q.normal,corner);
                                minimum=min(minimum,v); maximum=max(maximum,v);
                            }
                            screen.possible[k]=q.offset>=minimum-2e-6 && q.offset<=maximum+2e-6;
                        } else {
                            const Vec2 closest{clamp(q.center.x,lo.x,max(lo.x,hi.x)),
                                               clamp(q.center.y,lo.y,max(lo.y,hi.y))};
                            double farthest=0.;
                            for (const auto corner : corners)
                                farthest=max(farthest,len2(corner-q.center));
                            screen.possible[k]=len2(closest-q.center)<=q.radius+2e-6 &&
                                               farthest+2e-6>=q.radius;
                        }
                    }
                    return screen;
                };
                const auto localize_slide=[&](const auto& lock,const AngleScreen& screen,
                                              const ContactLocus& primary) {
                    using contact_paths::margin;
                    const double inf=numeric_limits<double>::infinity();
                    Slide slide{primary.normal*primary.offset,perp_left(primary.normal),{-inf,inf}};
                    if (!clip(slide.range,slide.offset.x,slide.direction.x,
                              screen.origin_lo.x-margin,screen.origin_hi.x+margin) ||
                        !clip(slide.range,slide.offset.y,slide.direction.y,
                              screen.origin_lo.y-margin,screen.origin_hi.y+margin) ||
                        slide.range.first>slide.range.second) return pair{slide,vector<Interval>{}};
                    const auto& r=relations[lock.relation];
                    vector<double> cuts{slide.range.first,slide.range.second};
                    contact_groups::slide_events(r,catalog.moving[r.moving],catalog.fixed[r.fixed],
                                                 lock.turn,slide.offset,slide.direction,cuts);
                    erase_if(cuts,[&](double t){return t<slide.range.first || t>slide.range.second;});
                    sort(cuts.begin(),cuts.end());
                    cuts.erase(unique(cuts.begin(),cuts.end()),cuts.end());
                    vector<Interval> on_face;
                    const auto touching=[&](double t) {
                        const auto distance=gap(r,lock.turn,slide.offset+slide.direction*t);
                        return distance && abs(*distance)<=contact_groups::contact_epsilon;
                    };
                    for (size_t k=0;k<cuts.size();++k) {
                        const double t=cuts[k];
                        if (touching(t)) on_face.emplace_back(t,t);
                        if (k+1<cuts.size() && touching((t+cuts[k+1])*.5))
                            on_face.emplace_back(t,cuts[k+1]);
                    }
                    if (on_face.empty()) return pair{slide,move(on_face)};
                    on_face=sweep::merge(move(on_face),true);
                    if (!support_bounds.empty()) {
                        vector<Interval> possible;
                        const Vec2 shape_lo=screen.origin_lo*-1.,shape_hi=Vec2{width,depth}-screen.origin_hi;
                        const Vec2 extent=shape_hi-shape_lo;
                        for (const auto& base : support_bounds) {
                            const Vec2 max_cover{min(extent.x,base.hi.x-base.lo.x),
                                                 min(extent.y,base.hi.y-base.lo.y)};
                            if (max_cover.x*max_cover.y+margin<minimum_support ||
                                max_cover.x<=0. || max_cover.y<=0.) continue;
                            const Vec2 required{minimum_support/max_cover.y,minimum_support/max_cover.x};
                            for (auto range : on_face)
                                if (clip(range,slide.offset.x,slide.direction.x,
                                         base.lo.x-shape_hi.x+required.x-margin,
                                         base.hi.x-shape_lo.x-required.x+margin) &&
                                    clip(range,slide.offset.y,slide.direction.y,
                                         base.lo.y-shape_hi.y+required.y-margin,
                                         base.hi.y-shape_lo.y-required.y+margin) && range.first<=range.second)
                                    possible.push_back(range);
                        }
                        on_face=sweep::merge(move(possible),true);
                    }
                    if (on_face.empty()) return pair{slide,move(on_face)};
                    vector<Interval> blocked;
                    for (const auto witness : witnesses) {
                        const Vec2 point=slide.offset+lock.turn.apply(witness);
                        for (const auto& wall : blockers) {
                            Interval range=slide.range;
                            if (clip(range,point.x,slide.direction.x,wall.lo.x,wall.hi.x) &&
                                clip(range,point.y,slide.direction.y,wall.lo.y,wall.hi.y) &&
                                range.first<range.second) blocked.push_back(range);
                        }
                    }
                    blocked=sweep::merge(move(blocked),false);
                    vector<Interval> free;
                    for (auto [lo,hi] : on_face) {
                        for (const auto& [a,b] : blocked) {
                            if (b<=lo || a>=hi) continue;
                            if (a>=lo) free.emplace_back(lo,a);
                            lo=max(lo,b);
                        }
                        if (lo<=hi) free.emplace_back(lo,hi);
                    }
                    return pair{slide,move(free)};
                };
                const auto intersect_ranges=[](const vector<Interval>& a,const vector<Interval>& b) {
                    vector<Interval> out;
                    size_t i=0,j=0;
                    while (i<a.size() && j<b.size()) {
                        const double lo=max(a[i].first,b[j].first),hi=min(a[i].second,b[j].second);
                        if (lo<=hi) out.emplace_back(lo,hi);
                        if (a[i].second<b[j].second) ++i;
                        else ++j;
                    }
                    return out;
                };
                const auto sweep_slide=[&](AngleScreen& screen,contact_events::Rotation turn,
                                            Slide slide,const vector<Interval>& coarse) {
                    using contact_paths::margin;
                    if (!screen.rotated) screen.rotated=rotate(form.poly,turn.c,turn.s);
                    const auto& shape=*screen.rotated;
                    slide.range={coarse.front().first-margin,coarse.back().second+margin};
                    if (inner_cover_proves_blocked(cover_at(turn),slide,z,form.height))
                        return vector<Interval>{};
                    exact_contact_slides.fetch_add(1,memory_order_relaxed);
                    auto free=intersect_ranges(coarse,collision_free_ranges(shape,slide,z,form.height,prior,margin));
                    if (!free.empty() && z!=0.) {
                        vector<Interval> supported;
                        slide.range={free.front().first-margin,free.back().second+margin};
                        const double required=max(0.,minimum_support-margin);
                        for (const auto& lower : prior) {
                            if (abs(z-lower.top())>geometric_epsilon ||
                                poly_area_abs(lower.poly())+geometric_epsilon<required) continue;
                            auto ranges=sweep::covered_support(shape,lower.poly(),slide.direction,
                                                               slide.offset,slide.range,required);
                            for (auto [lo,hi] : ranges) supported.emplace_back(lo-margin,hi+margin);
                        }
                        free=intersect_ranges(free,sweep::merge(move(supported),true));
                    }
                    if (!free.empty()) surviving_contact_slides.fetch_add(1,memory_order_relaxed);
                    return free;
                };
                const size_t lock_count=circle ? n : catalog.locks.size();
                for (size_t i=start[1];i<lock_count;++i) {
                    const auto lock=circle ? contact_events::Catalog::Lock{i,{}} : catalog.locks[i];
                    cursor.after={slot,fi,zi,0,i,i==start[1] ? start[2] : 0};
                    if (stop()) return candidates;
                    worked=true;
                    auto& screen=screen_at(lock.turn);
                    if (!screen.possible[lock.relation]) continue;
                    optional<pair<Slide,vector<Interval>>> localized;
                    ContactLocus primary;
                    if (groups) {
                        const auto& r=relations[lock.relation];
                        primary=contact_events::locus(r,catalog.moving[r.moving],catalog.fixed[r.fixed],lock.turn);
                        if (primary.kind==ContactLocus::Kind::Line) {
                            localized=localize_slide(lock,screen,primary);
                            if (localized->second.empty()) continue;
                        }
                    }
                    const size_t first=i==start[1] ? start[2] : (circle ? i+1 : 0);
                    optional<vector<Interval>> swept;
                    for (size_t j=first;j<n;++j) {
                        cursor.after={slot,fi,zi,0,i,j};
                        if (stop()) return candidates;
                        worked=true;
                        if (!screen.possible[j] || (j<lock.relation && screen.locking[j]) ||
                            !catalog.compatible(lock.relation,j)) continue;
                        active={&relations[lock.relation],&relations[j],nullptr};
                        active_count=2;
                        if (!localized) {
                            ++equations;
                            contact_event_pairs.fetch_add(1,memory_order_relaxed);
                            catalog.at_rotation(active,active_count,lock.turn,accept);
                            continue;
                        }
                        const auto& second=relations[j];
                        const auto& moving_second=catalog.moving[second.moving];
                        const auto& fixed_second=catalog.fixed[second.fixed];
                        const auto& [slide,coarse]=*localized;
                        Interval finite{coarse.front().first,coarse.back().second};
                        if (!contact_paths::finite_slide(finite,second,moving_second,fixed_second,
                                                        lock.turn,slide.offset,slide.direction)) continue;
                        const auto q=contact_events::locus(second,moving_second,fixed_second,lock.turn);
                        if (q.kind==ContactLocus::Kind::Line && abs(cross2(primary.normal,q.normal))<1e-10)
                            continue;
                        const auto point_on_slide=[&](const Interval& range) {
                            const double left=max(range.first,finite.first),right=min(range.second,finite.second);
                            if (left>right) return false;
                            if (q.kind==ContactLocus::Kind::Line) {
                                const double base=dot2(q.normal,slide.offset)-q.offset;
                                const double rate=dot2(q.normal,slide.direction);
                                const auto [lo,hi]=minmax({base+rate*left,base+rate*right});
                                return lo<=contact_paths::margin && hi>=-contact_paths::margin;
                            }
                            const Vec2 delta=q.center-slide.offset;
                            const double closest=clamp(dot2(delta,slide.direction),left,right);
                            const double low=len2(delta-slide.direction*closest);
                            const double high=max(len2(delta-slide.direction*left),
                                                  len2(delta-slide.direction*right));
                            return low<=q.radius+contact_paths::margin && high>=q.radius-contact_paths::margin;
                        };
                        if (!swept) {
                            if (none_of(coarse.begin(),coarse.end(),point_on_slide)) continue;
                            swept=sweep_slide(screen,lock.turn,slide,coarse);
                            if (swept->empty()) break;
                        }
                        const auto& free=*swept;
                        if (none_of(free.begin(),free.end(),point_on_slide)) continue;
                        ++equations;
                        contact_event_pairs.fetch_add(1,memory_order_relaxed);
                        for (const auto origin : solve_contact_loci(primary,q)) {
                            const double t=dot2(origin-slide.offset,slide.direction);
                            if (none_of(free.begin(),free.end(),[&](const Interval& range) {
                                return t>=range.first-contact_paths::margin && t<=range.second+contact_paths::margin;
                            })) continue;
                            if (all_of(active.begin(),active.begin()+2,[&](const auto* r) {
                                return contact_events::valid_contact(*r,catalog.moving[r->moving],
                                           catalog.fixed[r->fixed],lock.turn,origin);
                            })) accept(lock.turn,origin);
                        }
                    }
                }
            }
            if (circle && !groups) continue;
            const auto& curved=catalog.curved;
            const size_t m=curved.size();
            optional<contact_paths::Reachable> reachable;
            if (groups && !circle && m>=2 && start[0]<=2)
                reachable.emplace(catalog,support_vertices,Vec2{width,depth},
                                  interior_points,interior,support_bounds,minimum_support);
            if (reachable && start[0]<=1) {
                vector<vector<size_t>> same_center(catalog.moving.size());
                for (size_t k=0;k<m;++k) {
                    const auto& local=catalog.moving[relations[curved[k]].moving];
                    if (local.line) continue;
                    for (size_t i=0;i<catalog.moving.size();++i) {
                        const auto& source=catalog.moving[i];
                        if (!source.line && len2(source.center-local.center)<1e-9)
                            same_center[i].push_back(k);
                    }
                }
                vector<optional<contact_paths::CenterRegion>> bounds(m);
                const auto region=[&](size_t i) -> const contact_paths::CenterRegion& {
                    auto& cached=bounds[i];
                    if (!cached) cached=reachable->center_region(curved[i]);
                    return *cached;
                };
                for (size_t i=start[0]==1 ? start[1] : 0;i+1<m;++i) {
                    const size_t a=curved[i];
                    const auto& partners=same_center[relations[a].moving];
                    const size_t j0=start[0]==1 && i==start[1] ? start[2] : i+1;
                    auto next=lower_bound(partners.begin(),partners.end(),j0);
                    for (;next!=partners.end();++next) {
                        const size_t j=*next,b=curved[j];
                        cursor.after={slot,fi,zi,1,i,j};
                        if (stop()) return candidates;
                        worked=true;
                        if (!catalog.compatible(a,b)) continue;
                        const auto overlap=reachable->shared_centers(a,b,region(i),region(j));
                        if (overlap.empty()) continue;
                        ++equations;
                        contact_event_circle_pairs.fetch_add(1,memory_order_relaxed);
                        active={&relations[a],&relations[b],nullptr};
                        active_count=2;
                        const auto& local=catalog.moving[relations[a].moving];
                        catalog.center_boundary_events(a,b,[&](auto turn,Vec2 origin) {
                            const double angle=wrap_angle_0_2pi(atan2(turn.s,turn.c));
                            if (contact_paths::Reachable::center_possible(overlap,
                                    origin+turn.apply(local.center),angle)) accept(turn,origin);
                        },[&](Vec2 center) {
                            return contact_paths::Reachable::center_possible(overlap,center);
                        });
                    }
                }
            } else if (!circle && start[0]<=1) {
                for (size_t i=start[0]==1 ? start[1] : 0;i+1<m;++i) {
                    const size_t j0=start[0]==1 && i==start[1] ? start[2] : i+1;
                    for (size_t j=j0;j<m;++j) {
                        cursor.after={slot,fi,zi,1,i,j};
                        if (stop()) return candidates;
                        worked=true;
                        if (!catalog.shares_moving_center(curved[i],curved[j]) ||
                            !catalog.compatible(curved[i],curved[j])) continue;
                        ++equations;
                        contact_event_circle_pairs.fetch_add(1,memory_order_relaxed);
                        active={&relations[curved[i]],&relations[curved[j]],nullptr};
                        active_count=2;
                        catalog.center_boundary_events(curved[i],curved[j],accept);
                    }
                }
            }

            // On curves without an angle lock, choose a third physical
            // contact. Solve its isolated angular roots exactly once.
            if (groups && !circle && m>=2 && start[0]<=2) {
                using namespace contact_paths;
                const Vec2 room{width,depth};
                const auto moving_feature=[&](size_t id) -> const Feature& {
                    return catalog.moving[relations[id].moving];
                };
                const auto fixed_feature=[&](size_t id) -> const Feature& {
                    return catalog.fixed[relations[id].fixed];
                };
                vector<Angles> domains;
                vector<size_t> curved_index(n,m);
                for (const size_t id : curved) {
                    curved_index[id]=domains.size();
                    domains.push_back(first_contact(relations[id],moving_feature(id),fixed_feature(id),
                                                    support_vertices,room));
                }
                const auto direct_pair=[&](size_t i,size_t j){return fixes_translation(catalog,curved[i],curved[j]);};
                const auto solve_local_triple=[&](const Angles& domain) {
                    ++equations;
                    contact_event_triples.fetch_add(1,memory_order_relaxed);
                    for (const auto turn : contact_events::triple_rotations(active,catalog.moving,catalog.fixed))
                        if (contains_angle(domain,atan2(turn.s,turn.c)))
                            catalog.at_rotation(active,3,turn,accept);
                };
                const size_t pair_start=start[0]==2 ? start[1] : 0;
                for (size_t i=pair_start/m;i+1<m;++i) {
                    const size_t j0=i==pair_start/m ? max(i+1,pair_start%m) : i+1;
                    for (size_t j=j0;j<m;++j) {
                        cursor.after={slot,fi,zi,2,i*m+j,0};
                        if (stop()) return candidates;
                        worked=true;
                        const size_t a=curved[i],b=curved[j];
                        if (!catalog.compatible(a,b)) continue;
                        const bool direct=direct_pair(i,j);
                        const auto common=direct ? 0 : reachable->common_bins(a,b);
                        if (!direct && !common) continue;
                        auto domain=intersection(domains[i],domains[j]);
                        intersect_loci(domain,catalog,a,b);
                        if (domain.empty()) continue;
                        if (!direct) {
                            // Construct the feasible enclosure of the first
                            // two contacts once, independent of the third.
                            if (j+1>=m) continue;
                            const bool shared=catalog.shares_moving_center(a,b);
                            mixed_paths_started.fetch_add(1,memory_order_relaxed);
                            const auto region=reachable->pair_regions(a,b,domain,common);
                            if (region.empty()) continue;
                            mixed_paths_survived.fetch_add(1,memory_order_relaxed);
                            for (const auto& [c,nearby] : reachable->neighbors(region,b)) {
                                const size_t k=curved_index[c];
                                if (direct_pair(i,k) || direct_pair(j,k) ||
                                    (shared && catalog.shares_moving_center(a,c)) ||
                                    !catalog.compatible(a,c) || !catalog.compatible(b,c)) continue;
                                // Three parallel line loci cannot determine
                                // a translation at any heading.
                                if (relations[a].kind==Kind::arc_line &&
                                    relations[b].kind==Kind::arc_line &&
                                    relations[c].kind==Kind::arc_line &&
                                    !fixes_translation(catalog,a,b,1e-9) &&
                                    !fixes_translation(catalog,a,c,1e-9) &&
                                    !fixes_translation(catalog,b,c,1e-9)) continue;
                                auto common=intersection(intersection(domain,domains[k]),nearby);
                                intersect_loci(common,catalog,a,c);
                                intersect_loci(common,catalog,b,c);
                                if (common.empty()) continue;
                                active={&relations[a],&relations[b],&relations[c]};
                                active_count=3;
                                solve_local_triple(common);
                            }
                            continue;
                        }
                        contact_paths_started.fetch_add(1,memory_order_relaxed);
                        const Path path=between(catalog,a,b);
                        finite_span(domain,path,moving_feature(a),fixed_feature(a));
                        finite_span(domain,path,moving_feature(b),fixed_feature(b));
                        clip_path(domain,path,support_vertices,room,witnesses,blockers,support_bounds,minimum_support);
                        if (domain.empty()) continue;
                        const auto possible=interior.possible_angles(domain,path,interior_points);
                        if (possible.empty()) {
                            ++work.paths_blocked;
                            continue;
                        }
                        contact_paths_survived.fetch_add(1,memory_order_relaxed);
                        feasible_pose=false;
                        const auto emit_on_path=[&](double angle) {
                            const contact_events::Rotation turn{cos(angle),sin(angle)};
                            const auto origin=path.at(angle);
                            for (size_t q=0;q<active_count;++q) {
                                const auto& r=*active[q];
                                if (!contact_events::valid_contact(r,catalog.moving[r.moving],
                                                                 catalog.fixed[r.fixed],turn,origin)) return;
                            }
                            accept(turn,origin);
                        };
                        vector<double> nearest;
                        optional<vector<Region>> mixed;
                        for (const auto& range : domain) {
                            if (contains_angle(possible,range.first)) nearest.push_back(range.first);
                            if (contains_angle(possible,range.second)) nearest.push_back(range.second);
                        }
                        for (size_t k=0;k<m;++k) {
                            if (k==i || k==j || (k<j && direct_pair(i,k)) || (k<i && direct_pair(j,k)))
                                continue;
                            const size_t c=curved[k];
                            if (!catalog.compatible(a,c) || !catalog.compatible(b,c) ||
                                (catalog.shares_moving_center(a,b) && catalog.shares_moving_center(a,c)))
                                continue;
                            auto local_domain=intersection(domain,domains[k]);
                            intersect_loci(local_domain,catalog,a,c);
                            intersect_loci(local_domain,catalog,b,c);
                            if (local_domain.empty()) continue;
                            active={&relations[a],&relations[b],&relations[c]};
                            active_count=3;
                            if (relations[c].kind!=Kind::arc_line) {
                                if (!mixed) {
                                    mixed_paths_started.fetch_add(1,memory_order_relaxed);
                                    mixed=reachable->pair_regions(a,b,domain);
                                    if (!mixed->empty())
                                        mixed_paths_survived.fetch_add(1,memory_order_relaxed);
                                }
                                local_domain=intersection(possible,reachable->next(c,*mixed,local_domain));
                                if (!local_domain.empty()) solve_local_triple(local_domain);
                                continue;
                            }
                            finite_span(local_domain,path,moving_feature(c),fixed_feature(c));
                            if (local_domain.empty()) continue;
                            const auto wave=arc_clearance(path,relations[c],moving_feature(c),fixed_feature(c));
                            vector<double> roots;
                            const auto root_domain=intersection(local_domain,possible);
                            if (root_domain.empty()) continue;
                            const bool crosses=any_of(root_domain.begin(),root_domain.end(),[&](Range range) {
                                const auto [lo,hi]=wave.extent(range);
                                return lo<=margin && hi>=-margin;
                            });
                            if (crosses) {
                                ++equations;
                                wave.roots(0.,roots);
                            }
                            for (double angle : roots)
                                if (contains_angle(root_domain,angle)) {
                                    contact_path_roots.fetch_add(1,memory_order_relaxed);
                                    emit_on_path(angle);
                                }
                            for (auto [lo,hi] : local_domain) {
                                if (contains_angle(possible,lo)) nearest.push_back(lo);
                                if (contains_angle(possible,hi)) nearest.push_back(hi);
                                const double minimum=wrap_angle_0_2pi(atan2(wave.s,wave.c)+PI);
                                if (minimum>lo && minimum<hi && contains_angle(possible,minimum) && wave.at(minimum)>=0.)
                                    nearest.push_back(minimum);
                            }
                        }
                        if (!feasible_pose) {
                            // Keep two exact contacts when a third cannot be
                            // made. Endpoints and stationary gaps are events
                            // on the path, not angular step samples.
                            active={&relations[a],&relations[b],nullptr};
                            active_count=2;
                            sort(nearest.begin(),nearest.end());
                            nearest.erase(unique(nearest.begin(),nearest.end()),nearest.end());
                            for (double angle : nearest) emit_on_path(angle);
                        }
                    }
                }
            } else if (!circle && m>=3 && start[0]<=2) {
                const size_t attempt_pair=start[0]==2 ? start[1] : 0;
                for (size_t i=attempt_pair/m;i+2<m;++i) {
                    const size_t j0=i==attempt_pair/m ? max(i+1,attempt_pair%m) : i+1;
                    for (size_t j=j0;j+1<m;++j) {
                        const size_t pair=i*m+j;
                        const size_t k0=start[0]==2 && attempt_pair==pair ? start[2] : j+1;
                        cursor.after={slot,fi,zi,2,pair,k0};
                        if (stop()) return candidates;
                        worked=true;
                        if (!catalog.compatible(curved[i],curved[j])) continue;
                        const bool shared_center=catalog.shares_moving_center(curved[i],curved[j]);
                        for (size_t k=k0;k<m;++k) {
                            cursor.after={slot,fi,zi,2,pair,k};
                            if (stop()) return candidates;
                            // A third contact on the same circle does not fix yaw.
                            if (shared_center && catalog.shares_moving_center(curved[i],curved[k])) continue;
                            if (!catalog.compatible(curved[i],curved[k]) ||
                                !catalog.compatible(curved[j],curved[k])) continue;
                            ++equations;
                            contact_event_triples.fetch_add(1,memory_order_relaxed);
                            active={&relations[curved[i]],&relations[curved[j]],&relations[curved[k]]};
                            active_count=3;
                            const auto roots=contact_events::triple_rotations(active,catalog.moving,catalog.fixed);
                            for (const auto rotation : roots)
                                catalog.at_rotation(active,active_count,rotation,accept);
                        }
                    }
                }
            }
            if (!groups) continue;

            // At a locked heading, keep the primary contact and slide over
            // the feasible intervals. Reserve the one-side fallback for
            // supporting faces with no feasible two-side pose.
            sliding=true;
            vector<size_t> unresolved_supports;
            if (z==0. && !groups->resolved_supports.contains({fi,0})) unresolved_supports.push_back(0);
            if (z!=0.) {
                const double required=support_ratio*poly_area_abs(form.poly);
                for (size_t i=0;i<prior.size();++i)
                    if (abs(prior[i].top()-z)<=geometric_epsilon &&
                        !groups->resolved_supports.contains({fi,i+1}) &&
                        poly_area_abs(prior[i].poly())+geometric_epsilon>=required)
                        unresolved_supports.push_back(i+1);
            }
            if (unresolved_supports.empty()) continue;
            const size_t lock_count=circle ? n : catalog.locks.size();
            const size_t first_lock=start[0]==3 ? start[1] : 0;
            for (size_t i=first_lock;i<lock_count;++i) {
                const auto lock=circle ? contact_events::Catalog::Lock{i,{}} : catalog.locks[i];
                const size_t first_support=start[0]==3 && i==first_lock ? start[2] : 0;
                cursor.after={slot,fi,zi,3,i,first_support};
                if (stop()) return candidates;
                worked=true;
                const auto& primary=relations[lock.relation];
                const auto& local=catalog.moving[primary.moving];
                const auto& world=catalog.fixed[primary.fixed];
                const auto q=contact_events::locus(primary,local,world,lock.turn);
                using contact_groups::contact_epsilon;
                if (q.kind!=ContactLocus::Kind::Line) continue;
                const double infinity=numeric_limits<double>::infinity();
                Slide slide{q.normal*q.offset,perp_left(q.normal),{-infinity,infinity}};
                const Poly shape=rotate(form.poly,lock.turn.c,lock.turn.s);
                bool inside=true;
                for (const Vec2 local : support_vertices) {
                    const Vec2 p{lock.turn.c*local.x-lock.turn.s*local.y,
                                 lock.turn.s*local.x+lock.turn.c*local.y};
                    const Vec2 base=p+slide.offset;
                    if (!clip(slide.range,base.x,slide.direction.x,0.,width) ||
                        !clip(slide.range,base.y,slide.direction.y,0.,depth)) {
                        inside=false;
                        break;
                    }
                }
                if (!inside || slide.range.first>slide.range.second) continue;
                optional<vector<Interval>> free;
                vector<double> finite_ends;
                contact_groups::slide_events(primary,local,world,lock.turn,
                                             slide.offset,slide.direction,finite_ends);
                for (const size_t support : unresolved_supports) {
                    if (support<first_support) continue;
                    cursor.after={slot,fi,zi,3,i,support};
                    if (stop()) return candidates;
                    const double required=support_ratio*poly_area_abs(shape);
                    if (!free) {
                        if (inner_cover_proves_blocked(cover_at(lock.turn),slide,z,form.height))
                            break;
                        free=collision_free_ranges(shape,slide,z,form.height,prior);
                    }
                    if (free->empty()) break;
                    auto supported=support ?
                        sweep::covered_support(shape,prior[support-1].poly(),slide.direction,
                                               slide.offset,slide.range,required) :
                        vector<Interval>{slide.range};
                    expected_support=support;
                    for (const auto& [a,b] : *free) for (const auto& [c,d] : supported) {
                        const double lo=max(a,c),hi=min(b,d);
                        if (lo>hi) continue;
                        vector<double> endpoints{lo,hi};
                        for (const double t : finite_ends)
                            if (t>=lo && t<=hi) endpoints.push_back(t);
                        sort(endpoints.begin(),endpoints.end());
                        endpoints.erase(unique(endpoints.begin(),endpoints.end()),endpoints.end());
                        // Partition by the primary finite span. Gap events
                        // outside these intervals cannot preserve the anchor.
                        vector<Interval> primary_ranges;
                        const auto preserves_primary=[&](double t) {
                            const auto p=gap(primary,lock.turn,slide.offset+slide.direction*t);
                            return p && abs(*p)<=contact_epsilon;
                        };
                        for (size_t j=0;j<endpoints.size();++j) {
                            const double t=endpoints[j];
                            if (preserves_primary(t)) primary_ranges.emplace_back(t,t);
                            if (j+1<endpoints.size() && preserves_primary((t+endpoints[j+1])/2.))
                                primary_ranges.emplace_back(t,endpoints[j+1]);
                        }
                        if (primary_ranges.empty()) continue;
                        struct Trial { double distance,t; const contact_events::Relation* second; };
                        vector<Trial> trials;
                        for (const auto& r : relations) {
                            if (fixed_ids[r.fixed]==fixed_ids[primary.fixed]) continue;
                            vector<double> events;
                            contact_groups::slide_events(r,catalog.moving[r.moving],catalog.fixed[r.fixed],
                                                         lock.turn,slide.offset,slide.direction,events);
                            for (const auto& [left,right] : primary_ranges) {
                                events.push_back(left);
                                events.push_back(right);
                            }
                            for (const double t : events) {
                                if (!isfinite(t) || none_of(primary_ranges.begin(),primary_ranges.end(),
                                    [&](const auto& interval){return t>=interval.first && t<=interval.second;}))
                                    continue;
                                const auto distance=gap(r,lock.turn,slide.offset+slide.direction*t);
                                if (distance && *distance>=-contact_epsilon)
                                    trials.push_back({max(0.,*distance),t,&r});
                            }
                        }
                        stable_sort(trials.begin(),trials.end(),
                                    [](const Trial& a,const Trial& b){return a.distance<b.distance;});
                        const contact_groups::Support surface{fi,support};
                        for (const auto& trial : trials) {
                            const auto current=groups->fallbacks.find(surface);
                            if (current!=groups->fallbacks.end() &&
                                get<0>(current->second.second.score)==-1 &&
                                trial.distance>get<1>(current->second.second.score)+contact_epsilon) break;
                            active={&primary,trial.second,nullptr};
                            active_count=2;
                            accept(lock.turn,slide.offset+slide.direction*trial.t);
                        }
                        if (groups->fallbacks.contains(surface)) continue;
                        active={&primary,nullptr,nullptr};
                        active_count=1;
                        for (const auto& [left,right] : primary_ranges)
                            for (const double t : {left,right,(left+right)/2.})
                                accept(lock.turn,slide.offset+slide.direction*t);
                    }
                }
            }
        }
    }
    if (groups) {
        publish_finished([](size_t,size_t){return true;});
        cursor.contact_group_workspace.reset();
    }
    cursor.finished=true;
    return candidates;
}
