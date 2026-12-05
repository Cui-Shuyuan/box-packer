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
    for (const auto& wall : walls)
        fixed_features.push_back({LineContact{wall.a,wall.b,wall.normal,
            wall.physical_wall_offset.value_or(wall.offset),0.},wall.z,wall.top});
    for (size_t index=0;index<prior.size();++index) {
        const auto& tile=prior[index];
        auto contacts=target_contact_primitives(tile);
        if (contacts.empty()) {
            for (const auto& side : target_anchor_faces(tile,false))
                contacts.emplace_back(LineContact{side.a,side.b,side.normal,side.offset,0.});
        }
        for (auto& contact : contacts) {
            const auto [lo,hi]=contact_primitive_bounds(contact);
            fixed_features.push_back({move(contact),tile.z,tile.top(),fixed_features.size(),lo,hi,index});
        }
    }

    for (size_t fi=resume ? (*resume)[1] : 0;fi<shapes[type].size();++fi) {
        const auto& form=shapes[type][fi];
        if (diagnostics) diagnostics->set_form(fi);
        auto typed=feature_contact_primitives(form);
        vector<ContactPrimitive> moving;
        if (typed) moving=typed->primitives;
        else for (const auto& side : anchor_faces(form.poly,false))
            moving.emplace_back(LineContact{side.a,side.b,side.normal,side.offset,0.});

        vector<double> levels{0.};
        for (const auto& tile : prior) {
            if (layered) levels.push_back(tile.top());
            if (tile.z>=form.height) levels.push_back(tile.z-form.height);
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
            for (const auto& feature : fixed_features) {
                if (min(z+form.height,feature.top)-max(z,feature.z)<=geometric_epsilon) continue;
                if (feature.owner!=numeric_limits<size_t>::max() &&
                    !target_primitive_is_exposed(feature.primitive,feature.owner,z,form.height,prior))
                    continue;
                fixed.push_back(feature.primitive);
            }
            const contact_events::Catalog catalog(moving,fixed);
            const auto& relations=catalog.relations;
            const size_t n=relations.size();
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
                        catalog.at_rotation({&relations[lock.relation],&relations[j],nullptr},2,
                                            lock.turn,accept);
                    }
                }
            }
            if (circle) continue;
            const auto& curved=catalog.curved;
            const size_t m=curved.size();
            if (start[0]<=1) {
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
                        catalog.center_boundary_events(curved[i],curved[j],accept);
                    }
                }
            }

            // On curves without an angle lock, choose a third physical
            // contact. Solve its isolated angular roots exactly once.
            if (m<3) continue;
            const auto attempt_pair=start[0]==2 ? start[1] : 0;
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
                        // An extra contact on the same circle checks its centre,
                        // but cannot fix the heading. The endpoint stage handles it.
                        if (shared_center && catalog.shares_moving_center(curved[i],curved[k])) continue;
                        if (!catalog.compatible(curved[i],curved[k]) ||
                            !catalog.compatible(curved[j],curved[k])) continue;
                        ++equations;
                        contact_event_triples.fetch_add(1,memory_order_relaxed);
                        const array set{&relations[curved[i]],&relations[curved[j]],&relations[curved[k]]};
                        const auto roots=contact_events::triple_rotations(set,catalog.moving,catalog.fixed);
                        for (const auto rotation : roots) catalog.at_rotation(set,3,rotation,accept);
                    }
                }
            }
        }
    }
    cursor.finished=true;
    return candidates;
}
