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

    for (size_t fi=resume ? (*resume)[1] : 0;fi<shapes[type].size();++fi) {
        const auto& form=shapes[type][fi];
        if (groups && form.equivalent_flip) continue;
        if (diagnostics) diagnostics->set_form(fi);
        auto typed=feature_contact_primitives(form);
        vector<ContactPrimitive> moving;
        if (typed) moving=typed->primitives;
        else for (const auto& side : anchor_faces(form.poly,false))
            moving.emplace_back(LineContact{side.a,side.b,side.normal,side.offset,0.});

        const auto moving_ids=groups ? contact_groups::feature_ids(moving) : vector<size_t>{};
        vector<double> levels{0.};
        for (const auto& tile : prior) {
            if (layered) levels.push_back(tile.top());
            if (!groups && tile.z>=form.height) levels.push_back(tile.z-form.height);
        }
        sort(levels.begin(),levels.end());
        levels.erase(unique(levels.begin(),levels.end()),levels.end());
        for (size_t zi=resume && (*resume)[1]==fi ? (*resume)[2] : 0;zi<levels.size();++zi) {
            const double z=levels[zi];
            if ((at_floor_only[type] && z!=0.) || !height_ok(z+form.height)) continue;
            auto start=resume && (*resume)[1]==fi && (*resume)[2]==zi
                ? array{(*resume)[3],(*resume)[4],(*resume)[5]} : array<size_t,3>{};
            cursor.positioned=true;
            cursor.after={slot,fi,zi,start[0],start[1],start[2]};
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
                if (!isfinite(origin.x) || !isfinite(origin.y) ||
                    !isfinite(turn.c) || !isfinite(turn.s)) return;
                if (diagnostics) diagnostics->bump(PlacementRejectReason::PoseAttempt);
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
                    using contact_groups::contact_epsilon;
                    map<contact_groups::Number,double> constraints;
                    const auto add_contact=[&](const auto& r,double distance) {
                        auto [entry,fresh]=constraints.try_emplace(number(r),distance);
                        if (!fresh) entry->second=min(entry->second,distance);
                    };
                    for (size_t i=0;i<active_count;++i) {
                        const auto& r=*active[i];
                        auto distance=gap(r,turn,origin);
                        if (!distance || *distance < -contact_epsilon) return;
                        add_contact(r,max(0.,*distance));
                    }
                    if (!fits(tile,prior,true,profile,diagnostics)) return;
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
                };
                map<pair<double,double>,AngleScreen> screens;
                const auto screen_at=[&](contact_events::Rotation turn) -> const AngleScreen& {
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
                const size_t lock_count=circle ? n : catalog.locks.size();
                for (size_t i=start[1];i<lock_count;++i) {
                    const auto lock=circle ? contact_events::Catalog::Lock{i,{}} : catalog.locks[i];
                    cursor.after={slot,fi,zi,0,i,i==start[1] ? start[2] : 0};
                    if (stop()) return candidates;
                    worked=true;
                    const auto& screen=screen_at(lock.turn);
                    if (!screen.possible[lock.relation]) continue;
                    const size_t first=i==start[1] ? start[2] : (circle ? i+1 : 0);
                    for (size_t j=first;j<n;++j) {
                        cursor.after={slot,fi,zi,0,i,j};
                        if (stop()) return candidates;
                        worked=true;
                        if (!screen.possible[j] || (j<lock.relation && screen.locking[j]) ||
                            !catalog.compatible(lock.relation,j)) continue;
                        ++equations;
                        contact_event_pairs.fetch_add(1,memory_order_relaxed);
                        active={&relations[lock.relation],&relations[j],nullptr};
                        active_count=2;
                        catalog.at_rotation(active,active_count,lock.turn,accept);
                    }
                }
            }
            if (circle && !groups) continue;
            const auto& curved=catalog.curved;
            const size_t m=curved.size();
            if (!circle && start[0]<=1) {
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
            if (!circle && m>=3 && start[0]<=2) {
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
                for (const Vec2 p : shape.outer) {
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
                    if (!free) free=collision_free_ranges(shape,slide,z,form.height,prior);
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
        for (auto& [surface,fallback] : groups->fallbacks) {
            if (groups->resolved_supports.contains(surface)) continue;
            auto& [key,entry]=fallback;
            const auto previous=groups->groups.find(key);
            if (previous==groups->groups.end() || entry.score<previous->second.score)
                groups->groups.insert_or_assign(move(key),move(entry));
        }
        contact_group_count.fetch_add(groups->groups.size(),memory_order_relaxed);
        vector<contact_groups::Representative*> ranked;
        for (auto& [key,entry] : groups->groups) ranked.push_back(&entry);
        stable_sort(ranked.begin(),ranked.end(),[](const auto* a,const auto* b){return a->score<b->score;});
        for (auto* entry : ranked) {
            auto key=tile_key(entry->tile,entry->tile.poly());
            if (!emitted.insert(key).second) continue;
            entry->tile.exact_key=make_shared<const HashedTileKey>(move(key));
            if (get<0>(entry->score)==-1)
                contact_group_fallbacks.fetch_add(1,memory_order_relaxed);
            candidates.push_back(move(entry->tile));
            contact_event_candidates.fetch_add(1,memory_order_relaxed);
            if (diagnostics) diagnostics->bump(PlacementRejectReason::CandidateAccepted);
        }
        cursor.contact_group_workspace.reset();
    }
    cursor.finished=true;
    return candidates;
}
