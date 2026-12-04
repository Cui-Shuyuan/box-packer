// Experimental joint finite-domain neighbourhood solver. The existing geometry
// and final verifier are shared; the original executable is not modified.
#define main cavity_packer_original_main
#include "main.cpp"
#undef main
#include <random>

namespace local_repack {
struct Counters {
    uint64_t proposed=0, fixed_rejects=0, pair_checks=0, removed=0, nodes=0,
             leaves=0, contact_failures=0, accepted=0;
    uint64_t vertical_trials=0, vertical_infeasible=0, verified_moves=0, plateau_moves=0;
};
struct Deadline {
    chrono::steady_clock::time_point end;
    explicit Deadline(double seconds):end(chrono::steady_clock::now()+chrono::duration_cast<chrono::steady_clock::duration>(chrono::duration<double>(seconds))){}
    bool expired() const {return chrono::steady_clock::now()>=end;}
};
static double top(const Problem&pb,const Placement&p){return um2mm(p.z_um)+oriented_of(pb,p).height;}
static double height(const Problem&pb,const vector<Placement>&ps){double h=0;for(auto&p:ps)h=max(h,top(pb,p));return h;}
static string pose_key(const Placement&p){return to_string(p.version)+":"+to_string(p.orient)+":"+to_string(p.x_um)+":"+to_string(p.y_um)+":"+to_string(p.z_um);}

// With XY/orientation fixed, overlapping real footprints imply a vertical
// ordering. Preserve the incumbent ordering and propagate lower bounds through
// this DAG. This solves all Z positions together, without a Z sampling grid.
static vector<Placement> compact_z(const Problem&pb,const vector<Placement>&seed){
    vector<Poly> polygons;for(auto&p:seed)polygons.push_back(world_footprint(oriented_of(pb,p),p));
    vector<int> order(seed.size());iota(order.begin(),order.end(),0);
    stable_sort(order.begin(),order.end(),[&](int i,int j){return seed[i].z_um<seed[j].z_um;});
    vector<Placement> result=seed;
    for(size_t b=0;b<order.size();++b){int j=order[b];double z=0;
        for(size_t a=0;a<b;++a){int i=order[a];const auto&oi=oriented_of(pb,seed[i]);const auto&oj=oriented_of(pb,seed[j]);
            double ix=um2mm(seed[i].x_um),iy=um2mm(seed[i].y_um),jx=um2mm(seed[j].x_um),jy=um2mm(seed[j].y_um);
            if(ix+oi.bboxW<=jx+1e-9||jx+oj.bboxW<=ix+1e-9||iy+oi.bboxD<=jy+1e-9||jy+oj.bboxD<=iy+1e-9)continue;
            if(footprint_overlap_positive(polygons[i],polygons[j],1e-7))z=max(z,top(pb,result[i]));
        }
        result[j].z_um=mm2um(z);
    }
    return result;
}

// Insertion feasibility is monotone: adding a collision-free target cannot
// remove an already existing contact. Thus any eligible member of the current
// phase can be chosen; a stuck phase is a genuine failure for these poses.
static bool order_and_verify(const Problem&pb,const vector<Placement>&ps,Solution&sol,string&why,Deadline*dl=nullptr){
    vector<int> count(pb.parts.size());
    for(size_t i=0;i<ps.size();++i){
        if(dl&&dl->expired()){why="deadline";return false;}
        auto&p=ps[i];
        if(p.type<0||p.type>=(int)pb.parts.size()||!placement_in_bounds(pb,p,1e-6)){why="bounds/type";return false;}
        ++count[p.type];
        for(size_t j=0;j<i;++j)if(placements_collide(pb,p,ps[j],pb.cfg.collision_eps_mm)){why="collision";return false;}
    }
    for(size_t t=0;t<count.size();++t)if(count[t]!=pb.parts[t].quantity){why="quantity: "+pb.parts[t].id;return false;}
    vector<char> used(ps.size());vector<Placement> witness;
    for(int phase=0;phase<3;++phase){
        while(true){
            if(dl&&dl->expired()){why="deadline";return false;}
            bool any=false,progress=false;
            auto state=state_from_witness(pb,witness);CollisionAabbGrid cache;cache.build(pb,state);
            for(size_t i=0;i<ps.size();++i){
                if(used[i]||pb.parts[ps[i].type].phase!=phase)continue;
                any=true;
                if(evaluate_contacts_fast(pb,ps[i],state.placements,pb.cfg,&cache)){
                    used[i]=1;witness.push_back(ps[i]);progress=true;break;
                }
            }
            if(!any)break;
            if(!progress){why="contact order stuck in phase "+to_string(phase);return false;}
        }
    }
    if(dl&&dl->expired()){why="deadline";return false;}
    if(!verify_solution(pb,witness,pb.cfg,sol,why))return false;
    int last=-1;
    for(auto&p:witness){int ph=pb.parts[p.type].phase;if(ph<last){why="phase regression";return false;}last=ph;}
    sol.validation["phase_order_valid"]=true;
    sol.validation["final_verifier"]= "original slow evaluate_contacts + true-polygon collision";
    return true;
}

using Domain=vector<Placement>;
using Alive=vector<vector<int>>;

static bool planar_overlap(const Problem&pb,const Placement&a,const Poly&pa,const Placement&b,const Poly&pbPoly){
    const auto&oa=oriented_of(pb,a);
    const auto&ob=oriented_of(pb,b);
    const double ax=um2mm(a.x_um), ay=um2mm(a.y_um), bx=um2mm(b.x_um), by=um2mm(b.y_um);
    if(ax+oa.bboxW<=bx+1e-9||bx+ob.bboxW<=ax+1e-9||ay+oa.bboxD<=by+1e-9||by+ob.bboxD<=ay+1e-9)return false;
    return footprint_overlap_positive(pa,pbPoly,1e-7);
}

struct VerticalGraph {
    const Problem& problem;
    const vector<Placement>& reference;
    vector<Poly> footprints;
    vector<vector<char>> overlaps;
    vector<size_t> vertical_order;

    VerticalGraph(const Problem&pb,const vector<Placement>&ps):problem(pb),reference(ps),overlaps(ps.size(),vector<char>(ps.size())),vertical_order(ps.size()){
        for(auto&p:ps)footprints.push_back(world_footprint(oriented_of(pb,p),p));
        iota(vertical_order.begin(),vertical_order.end(),0);
        stable_sort(vertical_order.begin(),vertical_order.end(),[&](size_t a,size_t b){return ps[a].z_um<ps[b].z_um;});
        for(size_t i=0;i<ps.size();++i)for(size_t j=0;j<i;++j)
            overlaps[i][j]=overlaps[j][i]=planar_overlap(pb,ps[i],footprints[i],ps[j],footprints[j]);
    }

    // Store one longest predecessor chain per part in the reference layout.
    vector<vector<size_t>> critical_paths()const{
        vector<double> heights(reference.size());
        vector<vector<size_t>> paths(reference.size());
        for(size_t pos=0;pos<vertical_order.size();++pos){
            size_t j=vertical_order[pos];
            for(size_t k=0;k<pos;++k){size_t i=vertical_order[k];if(overlaps[i][j]&&heights[i]>heights[j]){heights[j]=heights[i];paths[j]=paths[i];}}
            heights[j]+=oriented_of(problem,reference[j]).height;
            paths[j].push_back(j);
        }
        return paths;
    }

    // Solve difference constraints for one ordering of the actual overlapping footprints.
    // Pin all frozen parts at their old Z and use the upper bounds to move only pieces
    // that must move. The optional alternate ordering is tried as a separate branch.
    bool solve(vector<Placement>&trial,const vector<char>&released,double ceiling,size_t focus,double focusTop,
               const vector<size_t>&order,const Deadline&deadline)const{
        const size_t n=trial.size();
        vector<vector<size_t>> above(n);
        vector<optional<Poly>> changed(n);
        vector<int64_t> low(n),high(n),thickness(n);
        for(size_t i=0;i<n;++i){
            const auto&p=trial[i];
            const auto&q=reference[i];
            if(p.version!=q.version||p.orient!=q.orient||p.x_um!=q.x_um||p.y_um!=q.y_um)
                changed[i]=world_footprint(oriented_of(problem,p),p);
            double h=oriented_of(problem,p).height;
            thickness[i]=mm2um(h);
            low[i]=released[i]?0:q.z_um;
            high[i]=mm2um(min(ceiling,i==focus?focusTop:ceiling)-h);
            if(!released[i])high[i]=min(high[i],q.z_um);
            if(low[i]>high[i])return false;
        }
        for(size_t pos=0;pos<n;++pos){
            if(deadline.expired())return false;
            size_t j=order[pos];
            for(size_t k=0;k<pos;++k){
                size_t i=order[k];
                bool overlap=(changed[i]||changed[j])?planar_overlap(problem,trial[i],changed[i]?*changed[i]:footprints[i],trial[j],changed[j]?*changed[j]:footprints[j]):overlaps[i][j];
                if(!overlap)continue;
                above[i].push_back(j);
                low[j]=max(low[j],low[i]+thickness[i]);
                if(low[j]>high[j])return false;
            }
        }
        for(auto it=order.rbegin();it!=order.rend();++it){
            size_t i=*it;
            for(size_t j:above[i])high[i]=min(high[i],high[j]-thickness[i]);
            if(low[i]>high[i])return false;
        }
        for(size_t i:order){
            trial[i].z_um=clamp(reference[i].z_um,low[i],high[i]);
            for(size_t j:above[i])low[j]=max(low[j],trial[i].z_um+thickness[i]);
        }
        return true;
    }
};
struct JointCsp {
    const Problem&pb;const vector<Placement>&seed;vector<int> released;
    vector<Domain> domains;vector<vector<vector<int8_t>>> compatibility;
    Counters&stats;Deadline&deadline;
    function<bool(const vector<Placement>&)> on_solution;
    bool timed_out=false;
    JointCsp(const Problem&p,const vector<Placement>&s,vector<int> ids,vector<Domain> ds,Counters&st,Deadline&dl)
        :pb(p),seed(s),released(move(ids)),domains(move(ds)),stats(st),deadline(dl){
        size_t n=domains.size();compatibility.resize(n,vector<vector<int8_t>>(n));
        for(size_t i=0;i<n;++i)for(size_t j=i+1;j<n;++j)
            compatibility[i][j].assign(domains[i].size()*domains[j].size(),-1);
    }
    bool compatible(size_t i,int a,size_t j,int b){
        if(i>j){swap(i,j);swap(a,b);}
        auto&v=compatibility[i][j][(size_t)a*domains[j].size()+b];
        if(v<0){++stats.pair_checks;v=!placements_collide(pb,domains[i][a],domains[j][b],pb.cfg.collision_eps_mm);}
        return v!=0;
    }
    bool propagate(Alive&alive){
        bool changed=true;
        while(changed){
            changed=false;
            for(size_t i=0;i<alive.size();++i)for(size_t j=0;j<alive.size();++j){
                if(i==j)continue;
                if(deadline.expired()){timed_out=true;return false;}
                vector<int> keep;keep.reserve(alive[i].size());
                for(int a:alive[i]){
                    if(deadline.expired()){timed_out=true;return false;}
                    bool support=false;
                    for(int b:alive[j]){if(compatible(i,a,j,b)){support=true;break;}}
                    if(support)keep.push_back(a);else{++stats.removed;changed=true;}
                }
                alive[i]=move(keep);if(alive[i].empty())return false;
            }
        }
        return true;
    }
    bool dfs(Alive alive){
        if(deadline.expired()){timed_out=true;return false;}
        ++stats.nodes;if(!propagate(alive))return false;
        size_t pick=alive.size(),smallest=numeric_limits<size_t>::max();
        for(size_t i=0;i<alive.size();++i)if(alive[i].size()>1&&alive[i].size()<smallest){pick=i;smallest=alive[i].size();}
        if(pick==alive.size()){
            ++stats.leaves;auto trial=seed;
            for(size_t i=0;i<released.size();++i)trial[released[i]]=domains[i][alive[i][0]];
            return on_solution&&on_solution(trial);
        }
        for(int a:alive[pick]){Alive next=alive;next[pick]={a};if(dfs(move(next)))return true;if(timed_out)return false;}
        return false;
    }
    bool solve(){
        Alive a;for(auto&d:domains){if(d.empty())return false;vector<int> indices(d.size());iota(indices.begin(),indices.end(),0);a.push_back(move(indices));}
        return dfs(move(a));
    }
};

static double separation(const Problem&pb,const Placement&a,const Placement&b){
    const auto&oa=oriented_of(pb,a);const auto&ob=oriented_of(pb,b);
    double ax=um2mm(a.x_um),ay=um2mm(a.y_um),az=um2mm(a.z_um),bx=um2mm(b.x_um),by=um2mm(b.y_um),bz=um2mm(b.z_um);
    double dx=max({ax-bx-ob.bboxW,bx-ax-oa.bboxW,0.0}),dy=max({ay-by-ob.bboxD,by-ay-oa.bboxD,0.0}),dz=max({az-bz-ob.height,bz-az-oa.height,0.0});
    return dx*dx+dy*dy+4*dz*dz;
}

static constexpr double height_epsilon=1e-6;

static double excess_height(const Problem&pb,const vector<Placement>&parts,double goal){
    double excess=0;
    for(const auto&p:parts)excess+=max(0.0,top(pb,p)-goal);
    return excess;
}

static vector<size_t> height_neighbourhood(const VerticalGraph&graph,const vector<vector<size_t>>&paths,
                                           size_t focus,double goal,size_t limit){
    const auto&pb=graph.problem;
    const auto&parts=graph.reference;
    vector<size_t> selected;
    vector<char> visited(parts.size());
    auto add=[&](size_t i){if(!visited[i]&&selected.size()<limit){visited[i]=1;selected.push_back(i);}};
    add(focus);
    // A shared immediate predecessor can constrain multiple peak boxes.
    if(paths[focus].size()>1){
        size_t predecessor=paths[focus][paths[focus].size()-2];
        add(predecessor);
        for(size_t i=0;i<paths.size();++i){
            if(top(pb,parts[i])>goal+height_epsilon&&paths[i].size()>1&&paths[i][paths[i].size()-2]==predecessor)add(i);
        }
    }
    for(auto it=paths[focus].rbegin();it!=paths[focus].rend();++it)add(*it);
    vector<size_t> nearby(parts.size());
    iota(nearby.begin(),nearby.end(),0);
    stable_sort(nearby.begin(),nearby.end(),[&](size_t a,size_t b){return separation(pb,parts[focus],parts[a])<separation(pb,parts[focus],parts[b]);});
    for(size_t i:nearby)add(i);
    return selected;
}

static vector<Placement> planar_moves(const Problem&pb,const vector<Placement>&parts,size_t slot,uint64_t seed,size_t cap){
    const auto&base=parts[slot];
    const auto&type=pb.parts[base.type];
    vector<size_t> anchors(parts.size());
    iota(anchors.begin(),anchors.end(),0);
    stable_sort(anchors.begin(),anchors.end(),[&](size_t a,size_t b){return separation(pb,base,parts[a])<separation(pb,base,parts[b]);});
    if(anchors.size()>12)anchors.resize(12);

    vector<vector<Placement>> versions;
    unordered_set<string> keys;
    for(size_t v=0;v<type.versions.size();++v){
        if(!type.versions[v].capacity_valid)continue;
        for(size_t o=0;o<type.versions[v].orientations.size();++o){
            auto pose=base;
            pose.version=(int)v;
            pose.orient=(int)o;
            pose.z_um=0;
            const auto&shape=oriented_of(pb,pose);
            double xmax=pb.boxL-shape.bboxW,ymax=pb.boxW-shape.bboxD;
            if(xmax<0||ymax<0||shape.height>pb.zmax)continue;
            double x=um2mm(base.x_um),y=um2mm(base.y_um);
            vector<Placement> moves;
            auto add=[&](double a,double b){
                pose.x_um=mm2um(clamp(a,0.0,xmax));
                pose.y_um=mm2um(clamp(b,0.0,ymax));
                if(pose.version==base.version&&pose.orient==base.orient&&pose.x_um==base.x_um&&pose.y_um==base.y_um)return;
                if(keys.insert(pose_key(pose)).second)moves.push_back(pose);
            };
            add(x,y);
            for(double delta:{0.25,1.0,2.0,5.0}){
                add(x-delta,y);add(x+delta,y);add(x,y-delta);add(x,y+delta);
            }
            add(0,y);add(xmax,y);add(x,0);add(x,ymax);
            add(0,0);add(0,ymax);add(xmax,0);add(xmax,ymax);
            size_t early=moves.size();
            for(size_t j:anchors){
                if(j==slot)continue;
                const auto&q=parts[j];
                const auto&anchor=oriented_of(pb,q);
                const double ax=um2mm(q.x_um),ay=um2mm(q.y_um);
                for(double bx:{ax-shape.bboxW,ax,ax+anchor.bboxW-shape.bboxW,ax+anchor.bboxW}){
                    add(bx,y);
                    for(double by:{ay-shape.bboxD,ay,ay+anchor.bboxD-shape.bboxD,ay+anchor.bboxD})add(bx,by);
                }
                for(double by:{ay-shape.bboxD,ay,ay+anchor.bboxD-shape.bboxD,ay+anchor.bboxD})add(x,by);
            }
            mt19937_64 rng(seed+v*23+o*29);
            shuffle(moves.begin()+early,moves.end(),rng);
            if(!moves.empty())versions.push_back(move(moves));
        }
    }
    vector<Placement> result;
    for(size_t k=0;result.size()<cap;++k){
        bool more=false;
        for(const auto&moves:versions){
            if(k>=moves.size())continue;
            result.push_back(moves[k]);
            more=true;
            if(result.size()>=cap)break;
        }
        if(!more)break;
    }
    return result;
}

struct StageCandidate {
    vector<Placement> parts;
    double excess;
    double height;
};

static bool better_stage(const StageCandidate&a,const StageCandidate&b){
    if(a.excess!=b.excess)return a.excess<b.excess;
    return a.height<b.height;
}

static string layout_key(const vector<Placement>&parts){
    vector<string> poses;
    for(const auto&p:parts)poses.push_back(to_string(p.type)+":"+pose_key(p));
    sort(poses.begin(),poses.end());
    string key;
    for(const auto&pose:poses)key+=pose+"|";
    return key;
}

static vector<StageCandidate> propose_stage_moves(const VerticalGraph&graph,const vector<size_t>&slots,
    size_t focus,double goal,double ceiling,double incumbentExcess,double bestHeight,size_t cap,
    uint64_t seed,Deadline&deadline,Counters&stats){
    const auto&pb=graph.problem;
    const auto&reference=graph.reference;
    vector<char> released(reference.size());
    for(size_t i:slots)released[i]=1;
    vector<StageCandidate> candidates;
    unordered_set<string> seen;
    auto tryLayout=[&](const vector<Placement>&poses,double focusTop,const vector<size_t>&order){
        auto trial=poses;
        ++stats.vertical_trials;
        if(!graph.solve(trial,released,ceiling,focus,focusTop,order,deadline)){
            if(!deadline.expired())++stats.vertical_infeasible;
            return;
        }
        const double high=height(pb,trial),excess=excess_height(pb,trial,goal);
        if(high>ceiling+height_epsilon||(excess>=incumbentExcess-height_epsilon&&high>=bestHeight-height_epsilon))return;
        if(seen.insert(layout_key(trial)).second)candidates.push_back({move(trial),excess,high});
    };

    auto alternate=graph.vertical_order;
    auto old=std::find(alternate.begin(),alternate.end(),focus);
    auto earlier=old;
    while(earlier!=alternate.begin()){
        --earlier;
        if(graph.overlaps[focus][*earlier])break;
    }
    if(earlier!=old&&graph.overlaps[focus][*earlier])rotate(earlier,old,old+1);
    double focusHeight=top(pb,reference[focus]);
    for(double target:{goal,max(goal,focusHeight-0.25),max(goal,focusHeight-0.08)})
        tryLayout(reference,target,graph.vertical_order);

    // Interleave changes to the peak part with changes to the closest parts in
    // its height chain. Later, combine two proposals from distinct slots.
    vector<vector<Placement>> moves;
    const size_t varied=min<size_t>(slots.size(),8);
    for(size_t k=0;k<varied;++k)moves.push_back(planar_moves(pb,reference,slots[k],seed+slots[k],max<size_t>(8,cap/varied)));
    for(size_t j=0;!deadline.expired();++j){
        bool more=false;
        for(size_t k=0;k<varied&&!deadline.expired();++k){
            if(j>=moves[k].size())continue;
            more=true;
            auto trial=reference;
            trial[slots[k]]=moves[k][j];
            tryLayout(trial,goal,graph.vertical_order);
            if(j<8&&alternate!=graph.vertical_order)tryLayout(trial,goal,alternate);
            for(size_t l=k+1;l<varied&&j<4&&!deadline.expired();++l){
                if(j>=moves[l].size())continue;
                trial[slots[l]]=moves[l][j];
                tryLayout(trial,goal,graph.vertical_order);
                trial[slots[l]]=reference[slots[l]];
            }
        }
        if(!more)break;
    }
    // Pieces stacked at the same XY can also slide together. Individual
    // moves are still available for layouts that break up the stack.
    for(size_t k=0;k<varied&&!deadline.expired();++k){
        size_t slot=slots[k];
        const auto&base=reference[slot];
        for(size_t j=0;j<min<size_t>(moves[k].size(),12)&&!deadline.expired();++j){
            const auto&m=moves[k][j];
            if(m.version!=base.version||m.orient!=base.orient)continue;
            auto trial=reference;
            size_t moved=0;
            bool inBounds=true;
            for(size_t i=0;i<reference.size();++i){
                const auto&p=reference[i];
                if(p.type!=base.type||p.version!=base.version||p.orient!=base.orient||p.x_um!=base.x_um||p.y_um!=base.y_um)continue;
                if(!released[i]){inBounds=false;break;}
                trial[i].x_um=m.x_um;
                trial[i].y_um=m.y_um;
                ++moved;
            }
            if(inBounds&&moved>1)tryLayout(trial,goal,graph.vertical_order);
        }
    }
    stable_sort(candidates.begin(),candidates.end(),better_stage);
    return candidates;
}

static Domain make_domain(const Problem&pb,const vector<Placement>&seed,int slot,const vector<char>&free,
                          double target,size_t cap,Counters&stats,Deadline&deadline,uint64_t diversitySeed=0){
    const Placement base=seed[slot];Domain out;unordered_set<string> seen;
    vector<int> anchors(seed.size());iota(anchors.begin(),anchors.end(),0);
    stable_sort(anchors.begin(),anchors.end(),[&](int a,int b){return separation(pb,base,seed[a])<separation(pb,base,seed[b]);});
    if(anchors.size()>16)anchors.resize(16);
    const auto&pt=pb.parts[base.type];
    struct Plan {int vi,oi;vector<pair<double,double>>xy;vector<double>z;size_t cursor=0;};
    vector<pair<int,int>> variants{{base.version,base.orient}};
    for(size_t vi=0;vi<pt.versions.size();++vi)if(pt.versions[vi].capacity_valid)
        for(size_t oi=0;oi<pt.versions[vi].orientations.size();++oi)
            if((int)vi!=base.version||(int)oi!=base.orient)variants.push_back({(int)vi,(int)oi});
    vector<Plan> plans;
    for(auto[vi,oi]:variants){
        const auto&o=pt.versions[vi].orientations[oi];if(o.height>target+1e-7||o.bboxW>pb.boxL||o.bboxD>pb.boxW)continue;
        Plan p;p.vi=vi;p.oi=oi;
        double bx=um2mm(base.x_um),by=um2mm(base.y_um),bz=um2mm(base.z_um),rx=pb.boxL-o.bboxW,ry=pb.boxW-o.bboxD;
        auto xy=[&](double x,double y){if(x>=-1e-7&&y>=-1e-7&&x<=rx+1e-7&&y<=ry+1e-7)p.xy.push_back({max(0.0,x),max(0.0,y)});};
        xy(bx,by);xy(0,0);xy(rx,0);xy(0,ry);xy(rx,ry);xy(bx,0);xy(bx,ry);xy(0,by);xy(rx,by);
        for(int j:anchors){if(j==slot)continue;const auto&q=seed[j];const auto&oq=oriented_of(pb,q);double x=um2mm(q.x_um),y=um2mm(q.y_um);
            vector<double>xx={x,x+oq.bboxW-o.bboxW,x-o.bboxW,x+oq.bboxW};
            vector<double>yy={y,y+oq.bboxD-o.bboxD,y-o.bboxD,y+oq.bboxD};
            for(double xxv:xx){xy(xxv,by);for(double yyv:yy)xy(xxv,yyv);}
            for(double yyv:yy)xy(bx,yyv);
            // Real polygon vertices provide extra critical alignments inside
            // a concave board's AABB; a box-only alignment list misses them.
            if(pt.versions[vi].shape.kind==ShapeDef::Kind::Box){
                for(const auto&v:oq.footprint.outer){
                    double vx=x+v.x,vy=y+v.y;
                    xy(vx,vy);xy(vx-o.bboxW,vy);xy(vx,vy-o.bboxD);xy(vx-o.bboxW,vy-o.bboxD);
                    xy(vx,by);xy(vx-o.bboxW,by);xy(bx,vy);xy(bx,vy-o.bboxD);
                }
            }
        }
        p.z={bz,0,target-o.height};
        for(auto&q:seed){double z=um2mm(q.z_um),zt=top(pb,q);p.z.push_back(z);p.z.push_back(zt);p.z.push_back(z-o.height);p.z.push_back(zt-o.height);}
        sort(p.z.begin(),p.z.end());p.z.erase(unique(p.z.begin(),p.z.end(),[](double a,double b){return fabs(a-b)<1e-6;}),p.z.end());
        p.z.erase(remove_if(p.z.begin(),p.z.end(),[&](double z){return z<-1e-7||z+o.height>target+1e-7;}),p.z.end());
        stable_sort(p.z.begin(),p.z.end(),[&](double a,double b){return fabs(a-bz)<fabs(b-bz);});
        // Keep incumbent/wall anchors first; diversify the remaining critical
        // alignments so a later neighbourhood need not repeat the same prefix.
        if(diversitySeed&&p.xy.size()>9){
            mt19937_64 rng(diversitySeed+(uint64_t)vi*1009+(uint64_t)oi*9176);
            shuffle(p.xy.begin()+9,p.xy.end(),rng);
        }
        if(!p.xy.empty()&&!p.z.empty())plans.push_back(move(p));
    }
    // Iterate finite critical alignments, not a three-dimensional millimetre
    // lattice. Plans receive equal attempts; cap is explicitly heuristic.
    size_t attempts=0;bool progress=true;
    while(progress&&attempts<18000&&!deadline.expired()){
        progress=false;
        for(auto&p:plans){
            size_t total=p.xy.size()*p.z.size();if(p.cursor>=total)continue;progress=true;
            size_t k=p.cursor++;auto[x,y]=p.xy[k/p.z.size()];double z=p.z[k%p.z.size()];
            Placement candidate{base.type,p.vi,p.oi,mm2um(x),mm2um(y),mm2um(max(0.0,z))};
            if(!seen.insert(pose_key(candidate)).second)continue;
            ++attempts;++stats.proposed;
            if(!placement_in_bounds(pb,candidate,1e-6)||top(pb,candidate)>target+1e-6)continue;
            bool bad=false;
            for(size_t j=0;j<seed.size();++j)if(!free[j]&&placements_collide(pb,candidate,seed[j],pb.cfg.collision_eps_mm)){bad=true;break;}
            if(bad){++stats.fixed_rejects;continue;}out.push_back(candidate);
            if(out.size()>=cap*4)break;
        }
        if(out.size()>=cap*4)break;
    }
    stable_sort(out.begin(),out.end(),[&](const Placement&a,const Placement&b){
        auto score=[&](const Placement&p){return fabs(um2mm(p.x_um-base.x_um))+fabs(um2mm(p.y_um-base.y_um))+4*fabs(um2mm(p.z_um-base.z_um))+(p.orient!=base.orient?5:0);};
        return score(a)<score(b);
    });
    // Keep the incumbent pose whenever allowed, even if its score is worse.
    bool keepBase=top(pb,base)<=target+1e-6;
    if(out.size()>cap){
        Domain diverse;vector<char> picked(out.size());map<string,size_t> buckets;
        for(size_t i=0;i<out.size()&&diverse.size()<cap;++i){const auto&p=out[i];
            string bucket=to_string(p.version)+":"+to_string(p.orient)+":"+to_string((int)floor(um2mm(p.x_um)/40))+":"+to_string((int)floor(um2mm(p.y_um)/40))+":"+to_string((int)floor(um2mm(p.z_um)/10));
            if(buckets[bucket]++<2){diverse.push_back(p);picked[i]=1;}
        }
        for(size_t i=0;i<out.size()&&diverse.size()<cap;++i)if(!picked[i])diverse.push_back(out[i]);
        out=move(diverse);
    }
    if(keepBase&&none_of(out.begin(),out.end(),[&](const Placement&p){return p==base;})){
        if(out.size()>=cap)out.pop_back();out.push_back(base);
    }
    return out;
}

static Json stats_json(const Counters&s){Json j(Json::Object{});j["proposed_poses"]=(int64_t)s.proposed;j["fixed_collision_rejections"]=(int64_t)s.fixed_rejects;j["pair_collision_checks"]=(int64_t)s.pair_checks;j["propagation_values_removed"]=(int64_t)s.removed;j["branch_nodes"]=(int64_t)s.nodes;j["complete_local_assignments"]=(int64_t)s.leaves;j["contact_order_failures"]=(int64_t)s.contact_failures;j["accepted_improvements"]=(int64_t)s.accepted;
    j["vertical_constraint_trials"]=(int64_t)s.vertical_trials;
    j["vertical_bound_rejections"]=(int64_t)s.vertical_infeasible;
    j["verified_stage_moves"]=(int64_t)s.verified_moves;
    j["same_height_moves"]=(int64_t)s.plateau_moves;
    return j;
}

static void save(const Problem&pb,const Solution&best,const string&outdir,const Counters&stats,const Json&history,const string&status,double initial){
    fs::create_directories(outdir);Json j(Json::Object{});
    j["schema"]="joint-neighbourhood-packer/v1";j["status"]=status;j["initial_height_mm"]=initial;j["total_height_mm"]=best.total_height;j["lid_height_mm"]=best.lid_height;
    j["physical_parts"]=(int64_t)best.witness.size();j["contact_tol_mm"]=pb.cfg.contact_tol_mm;j["statistics"]=stats_json(stats);j["neighbourhood_history"]=history;
    j["input_path"]=pb.source_path;j["ignored_types"]=Json(Json::Array{});
    j["validation"]=best.validation;j["placements_in_valid_insertion_order"]=solution_to_json(pb,best,1)["placements_in_valid_insertion_order"];
    j["limitations"]="Finite critical-alignment domains and bounded neighbourhoods; no global completeness/optimality guarantee. Geometry and content assumptions are inherited from the supplied input.";
    write_text_atomic((fs::path(outdir)/"best.json").string(),json_dump(j,2));
    SearchRunState run;run.solutions.push_back(best);write_scad_outputs(pb,run,outdir);
}

static void run_staged(const Problem&pb,Solution best,const string&outdir,double seconds,double roundSeconds,
                       double goal,size_t maxNeighbours,size_t cap,uint64_t randomSeed){
    const double initial=best.total_height;
    const double initialExcess=excess_height(pb,best.witness,goal);
    double bestExcess=initialExcess;
    vector<StageCandidate> archive{{best.witness,initialExcess,initial}};
    unordered_set<string> acceptedLayouts{layout_key(best.witness)};
    unordered_map<string,size_t> visits;
    Counters stats;
    Json history(Json::Array{});
    Deadline budget(seconds);
    auto writeProgress=[&](const string&status){
        save(pb,best,outdir,stats,history,status,initial);
        Json progress(Json::Object{});
        progress["goal_lid_mm"]=goal-pb.boxH;
        progress["initial_excess_mm"]=initialExcess;
        progress["best_layout_excess_mm"]=bestExcess;
        progress["lowest_excess_mm"]=archive.front().excess;
        progress["retained_layouts"]=(int64_t)archive.size();
        progress["rounds"]=(int64_t)history.a().size();
        progress["status"]=status;
        write_text_atomic((fs::path(outdir)/"stage-progress.json").string(),json_dump(progress,2));
    };

    for(size_t round=0;!budget.expired()&&best.total_height>goal+height_epsilon;++round){
        // Most rounds continue the strongest state; periodically revisit a
        // different verified state, with its own rotation through peak parts.
        size_t pick=round%4==3?1+(round/4)%max<size_t>(1,archive.size()-1):0;
        const auto base=archive[min(pick,archive.size()-1)];
        vector<size_t> peaks;
        for(size_t i=0;i<base.parts.size();++i)if(top(pb,base.parts[i])>goal+height_epsilon)peaks.push_back(i);
        if(peaks.empty())break;
        stable_sort(peaks.begin(),peaks.end(),[&](size_t a,size_t b){return top(pb,base.parts[a])>top(pb,base.parts[b]);});
        size_t visit=visits[layout_key(base.parts)]++;
        size_t focus=peaks[visit%peaks.size()];
        VerticalGraph graph(pb,base.parts);
        size_t n=min(maxNeighbours,size_t{8}+visit/peaks.size());
        auto slots=height_neighbourhood(graph,graph.critical_paths(),focus,goal,n);
        double remaining=chrono::duration<double>(budget.end-chrono::steady_clock::now()).count();
        if(remaining<=0)break;
        double available=min(roundSeconds,remaining);
        Deadline roundBudget(available);
        Deadline generation(min(2.5,available/3));
        auto candidates=propose_stage_moves(graph,slots,focus,goal,initial,base.excess,best.total_height,
                                            cap,randomSeed+round*100003,generation,stats);
        Json record(Json::Object{});
        record["round"]=(int64_t)round;
        record["focus_type"]=pb.parts[base.parts[focus].type].id;
        record["released_parts"]=Json(Json::Array{});
        for(size_t i:slots)record["released_parts"].push_back(pb.parts[base.parts[i].type].id);
        record["candidate_count"]=(int64_t)candidates.size();
        record["before_excess_mm"]=base.excess;
        record["status"]="no_verified_move";
        for(auto&candidate:candidates){
            if(roundBudget.expired())break;
            auto key=layout_key(candidate.parts);
            if(acceptedLayouts.count(key))continue;
            ++stats.leaves;
            Solution solution;
            string why;
            if(!order_and_verify(pb,candidate.parts,solution,why,&roundBudget)){
                if(why!="deadline"){
                    ++stats.contact_failures;
                    record["last_rejection"]=why;
                }
                continue;
            }
            ++stats.verified_moves;
            bool lower=solution.total_height<best.total_height-height_epsilon;
            bool tied=fabs(solution.total_height-best.total_height)<=height_epsilon;
            if(lower)++stats.accepted;
            if(fabs(solution.total_height-base.height)<=height_epsilon)++stats.plateau_moves;
            if(lower||(tied&&candidate.excess<bestExcess-height_epsilon)){
                bestExcess=candidate.excess;
                best=move(solution);
            }
            acceptedLayouts.insert(move(key));
            record["status"]=lower?"improved_height":"verified_stage_move";
            record["after_excess_mm"]=candidate.excess;
            record["candidate_height_mm"]=candidate.height;
            archive.push_back(move(candidate));
            stable_sort(archive.begin(),archive.end(),better_stage);
            if(archive.size()>4)archive.pop_back();
            break;
        }
        record["best_height_mm"]=best.total_height;
        history.push_back(record);
        writeProgress("searching");
        cout<<"stage_round="<<round<<" focus="<<record["focus_type"].s()<<" status="<<record["status"].s()
            <<" best_lid="<<best.lid_height<<" lowest_excess="<<archive.front().excess<<endl;
    }
    writeProgress(best.total_height<=goal+height_epsilon?"stage_target_reached":"time_limit_reached");
}

static bool selftest(){
    auto pb=parse_problem_text(R"({"box":{"inner_size_mm":[40,20,10]},"parts":[{"id":"A","phase":"public_board","quantity":1,"geometry":{"type":"box","size_mm":[20,20,10]}},{"id":"B","phase":"public_board","quantity":1,"geometry":{"type":"box","size_mm":[20,20,10]}}]})");
    int oa=find_orientation(pb,0,20,20,10),ob=find_orientation(pb,1,20,20,10);
    vector<Placement> seed={{0,0,oa,0,0,0},{1,0,ob,mm2um(20),0,0}};
    Placement a=seed[0],b=seed[1];a.x_um=mm2um(20);b.x_um=0;
    Counters s;Deadline dl(10);bool found=false;
    JointCsp csp(pb,seed,{0,1},{{a},{b}},s,dl);
    csp.on_solution=[&](const vector<Placement>&ps){Solution sol;string why;found=order_and_verify(pb,ps,sol,why);return found;};
    bool joint=csp.solve()&&found&&placements_collide(pb,a,seed[1],1e-6)&&placements_collide(pb,b,seed[0],1e-6);
    Placement badb=b;badb.x_um=mm2um(20);JointCsp bad(pb,seed,{0,1},{{a},{badb}},s,dl);bad.on_solution=[](auto&){return true;};bool empty=!bad.solve()&&s.removed>0;
    Solution sol;string why;bool counts=!order_and_verify(pb,{seed[0]},sol,why)&&why.find("quantity")!=string::npos;
    // Concave/holed footprints are not reduced to their AABBs by the CSP.
    auto hp=parse_problem_text(R"({"box":{"inner_size_mm":[60,60,10]},"parts":[{"id":"frame","phase":"public_board","quantity":1,"geometry":{"type":"polygon_extrusion","outer":[[0,0],[60,0],[60,60],[0,60]],"holes":[[[10,10],[50,10],[50,50],[10,50]]],"height_mm":10},"angles_deg":[0],"allow_flip":false},{"id":"fill","phase":"public_board","quantity":1,"geometry":{"type":"box","size_mm":[40,40,10]}}]})");
    Placement frame{0,0,0,0,0,0},fill{1,0,find_orientation(hp,1,40,40,10),mm2um(10),mm2um(10),0};
    bool hole=!placements_collide(hp,frame,fill,1e-6);
    Counters branchStats;JointCsp branch(pb,seed,{0,1},{{seed[0],a},{b,seed[1]}},branchStats,dl);
    branch.on_solution=[&](const vector<Placement>&ps){Solution verified;string err;return order_and_verify(pb,ps,verified,err);};
    bool branching=branch.solve()&&branchStats.nodes>=2;
    pb.boxH=40;pb.zmax=50;auto vertical=seed;vertical[1].x_um=0;vertical[1].z_um=mm2um(20);
    auto compacted=compact_z(pb,vertical);Solution verified;string err;
    bool zOk=order_and_verify(pb,vertical,sol,err)&&order_and_verify(pb,compacted,verified,err)&&fabs(verified.total_height-20)<1e-6&&height(pb,vertical)>verified.total_height;
    cout<<"joint_move_without_fixing_old_poses="<<joint<<"\nempty_domain_propagation="<<empty<<"\nmissing_component_rejected="<<counts<<"\nreal_hole_preserved="<<hole<<"\nMRV_branch_and_revalidate="<<branching<<"\njoint_Z_constraint_compaction="<<zOk<<"\n";
    return joint&&empty&&counts&&hole&&branching&&zOk;
}

int run(int argc,char**argv){
    string input,seedfile,outdir;double seconds=180,tol=2,roundSeconds=20;size_t cap=96,maxNeighbourhood=12;uint64_t randomSeed=1;
    bool addAids=false,verifyOnly=false,compactOnly=false;
    optional<double> stagedTarget;
    for(int i=1;i<argc;++i){string a=argv[i];auto next=[&](){if(i+1>=argc)throw runtime_error("missing argument for "+a);return string(argv[++i]);};
        if(a=="--selftest")return selftest()?0:1;
        else if(a=="--input")input=next();else if(a=="--seed")seedfile=next();else if(a=="--output")outdir=next();
        else if(a=="--time")seconds=stod(next());else if(a=="--contact-tol")tol=stod(next());else if(a=="--domain-cap")cap=stoull(next());
        else if(a=="--round-time")roundSeconds=stod(next());else if(a=="--max-neighbourhood")maxNeighbourhood=stoull(next());else if(a=="--random-seed")randomSeed=stoull(next());
        else if(a=="--staged-target-lid")stagedTarget=stod(next());
        else if(a=="--add-player-aids")addAids=true;else if(a=="--verify-only")verifyOnly=true;else if(a=="--compact-only")compactOnly=true;else throw runtime_error("unknown option "+a);
    }
    if(input.empty()||seedfile.empty()||outdir.empty()||!isfinite(seconds)||seconds<=0||!isfinite(roundSeconds)||roundSeconds<=0||cap<1||cap>4096||maxNeighbourhood<1||maxNeighbourhood>32)
        throw runtime_error("required: --input FILE --seed FILE --output DIR [--time SECONDS] [--round-time SECONDS] [--max-neighbourhood 1..32] [--domain-cap 1..4096] [--random-seed N] [--staged-target-lid MM]");
    Problem pb=parse_problem(parse_json_file(input),input);pb.cfg.contact_tol_mm=tol;
    if(stagedTarget&&(!isfinite(*stagedTarget)||pb.boxH+*stagedTarget<=0||pb.boxH+*stagedTarget>pb.zmax))
        throw runtime_error("staged target must give a positive total height within the hard lid limit");
    auto sj=parse_json_file(seedfile);string why;auto seed=parse_placements(pb,sj.at("placements_in_valid_insertion_order"),why);if(!why.empty())throw runtime_error(why);
    if(addAids){
        int aid=-1;for(size_t i=0;i<pb.parts.size();++i)if(pb.parts[i].id=="player-aids")aid=(int)i;
        if(aid<0)throw runtime_error("input does not contain player-aids");
        if(any_of(seed.begin(),seed.end(),[&](auto&p){return p.type==aid;}))throw runtime_error("seed already contains player-aids");
        int oi=0;double thickness=pb.parts[aid].versions[0].orientations[oi].height;
        double lift=thickness*pb.parts[aid].quantity;
        for(auto&p:seed)p.z_um+=mm2um(lift);
        for(int k=0;k<pb.parts[aid].quantity;++k)seed.push_back({aid,0,oi,0,0,mm2um(k*thickness)});
    }
    Solution best;if(!order_and_verify(pb,seed,best,why))throw runtime_error("seed validation failed: "+why);
    cout<<"validated_seed parts="<<seed.size()<<" height="<<best.total_height<<" lid="<<best.lid_height<<endl;
    Counters stats;Json history(Json::Array{});double initial=best.total_height;
    save(pb,best,outdir,stats,history,"validated_seed",initial);
    if(verifyOnly)return 0;
    if(stagedTarget&&!compactOnly){
        run_staged(pb,move(best),outdir,seconds,roundSeconds,pb.boxH+*stagedTarget,maxNeighbourhood,cap,randomSeed);
        return 0;
    }
    auto compacted=compact_z(pb,seed);Solution compactSol;string compactWhy;
    double compactHeight=height(pb,compacted);
    if(compactHeight<best.total_height-1e-6&&order_and_verify(pb,compacted,compactSol,compactWhy)){
        seed=move(compacted);best=move(compactSol);++stats.accepted;
        cout<<"joint_z_compaction accepted height="<<best.total_height<<" lid="<<best.lid_height<<endl;
    }else cout<<"joint_z_compaction candidate_height="<<compactHeight<<" accepted=no reason="<<compactWhy<<endl;
    save(pb,best,outdir,stats,history,"vertical_compaction_finished",initial);
    if(compactOnly)return 0;
    Json runConfig(Json::Object{});runConfig["time_budget_sec"]=seconds;runConfig["round_time_sec"]=roundSeconds;runConfig["max_neighbourhood"]=(int64_t)maxNeighbourhood;runConfig["domain_cap"]=(int64_t)cap;runConfig["random_seed"]=(int64_t)randomSeed;runConfig["input_path"]=input;runConfig["seed_path"]=seedfile;
    write_text_atomic((fs::path(outdir)/"run_config.json").string(),json_dump(runConfig,2));
    Deadline global(seconds);size_t round=0;unordered_set<string> exhaustedDomains;
    while(!global.expired()){
        // Alternate tight and broader reductions and grow the neighbourhood.
        double reductions[]={0.01,0.25,0.5,1.0};double reduction=reductions[round%4];double target=best.total_height-reduction;
        vector<int> ids;vector<char> free(seed.size());
        for(size_t i=0;i<seed.size();++i)if(top(pb,seed[i])>target+1e-6){ids.push_back((int)i);free[i]=1;}
        size_t levels=1+(maxNeighbourhood-1+2)/3;
        size_t desired=max(ids.size(),min(maxNeighbourhood,1+(round/4)%levels*3));
        // Release actual blockers of a small joint downward move before adding
        // merely nearby objects. Blockers are recomputed for every incumbent.
        for(size_t at=0;at<ids.size()&&ids.size()<desired;++at){
            Placement lowered=seed[ids[at]];lowered.z_um-=mm2um(reduction);
            if(lowered.z_um<0)continue;
            for(size_t j=0;j<seed.size()&&ids.size()<desired;++j)
                if(!free[j]&&placements_collide(pb,lowered,seed[j],pb.cfg.collision_eps_mm)){free[j]=1;ids.push_back((int)j);}
        }
        vector<pair<double,int>> neighbours;
        for(size_t i=0;i<seed.size();++i)if(!free[i]){
            double dist=1e100;for(int j:ids)dist=min(dist,separation(pb,seed[i],seed[j]));
            // Deterministic exploration among neighbours at the same distance.
            mt19937_64 tieRng(randomSeed+round*1009+i*9176);
            dist+=1e-5*(tieRng()%100000);neighbours.push_back({dist,(int)i});
        }
        sort(neighbours.begin(),neighbours.end());for(auto[d,i]:neighbours)if(ids.size()<desired){ids.push_back(i);free[i]=1;}
        auto now=chrono::steady_clock::now();double remain=chrono::duration<double>(global.end-now).count();Deadline local(min(roundSeconds,max(0.01,remain)));
        vector<Domain> domains;Json rec(Json::Object{});rec["round"]=(int64_t)round;rec["target_height_mm"]=target;rec["released_slots"]=Json(Json::Array{});rec["domain_sizes"]=Json(Json::Array{});
        bool emptyDomain=false;
        for(int i:ids){rec["released_slots"].push_back(i);domains.push_back(make_domain(pb,seed,i,free,target,cap,stats,local,randomSeed+round*100003+i*1009));rec["domain_sizes"].push_back((int64_t)domains.back().size());
            if(domains.back().empty()){emptyDomain=true;break;}if(local.expired())break;}
        bool improved=false;string rejection;
        string domainKey;
        if(!emptyDomain&&domains.size()==ids.size()&&!local.expired()){
            vector<string> variableKeys;
            for(size_t i=0;i<ids.size();++i){vector<string> poses;for(auto&p:domains[i])poses.push_back(pose_key(p));sort(poses.begin(),poses.end());string key=to_string(ids[i])+":";for(auto&pose:poses)key+=pose+";";variableKeys.push_back(move(key));}
            sort(variableKeys.begin(),variableKeys.end());domainKey=to_string(mm2um(target))+":";for(auto&key:variableKeys)domainKey+=key+"|";
        }
        if(!domainKey.empty()&&exhaustedDomains.count(domainKey))rec["status"]="duplicate_exhausted_domain_skipped";
        else if(domains.size()==ids.size()&&!emptyDomain&&!local.expired()){
            JointCsp csp(pb,seed,ids,move(domains),stats,local);
            csp.on_solution=[&](const vector<Placement>&trial){
                Solution sol;string err;if(!order_and_verify(pb,trial,sol,err,&local)){if(err!="deadline")++stats.contact_failures;rejection=err;return false;}
                if(sol.total_height>=best.total_height-1e-6)return false;
                best=move(sol);seed=trial;++stats.accepted;improved=true;return true;
            };
            csp.solve();rec["status"]=improved?"improved":csp.timed_out?"neighbourhood_time_limit":"finite_domain_exhausted";
            if(!improved&&!csp.timed_out)exhaustedDomains.insert(domainKey);
            if(improved)exhaustedDomains.clear();
        }else rec["status"]=emptyDomain&&!local.expired()?"empty_finite_domain":"domain_generation_time_limit";
        if(!rejection.empty())rec["last_rejection"]=rejection;
        rec["wall_seconds"]=chrono::duration<double>(chrono::steady_clock::now()-now).count();
        rec["best_height_mm"]=best.total_height;history.push_back(rec);
        save(pb,best,outdir,stats,history,"searching",initial);
        cout<<"round="<<round<<" released="<<ids.size()<<" status="<<rec["status"].s()<<" best_lid="<<best.lid_height<<" nodes="<<stats.nodes<<" removed="<<stats.removed<<endl;
        ++round;
    }
    save(pb,best,outdir,stats,history,"time_limit_reached",initial);
    cout<<"finished parts="<<best.witness.size()<<" lid="<<best.lid_height<<" improvements="<<stats.accepted<<endl;return 0;
}
} // namespace local_repack

int main(int argc,char**argv){try{return local_repack::run(argc,argv);}catch(const exception&e){cerr<<"local-repack: "<<e.what()<<endl;return 2;}}
