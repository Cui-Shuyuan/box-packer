// Included inside namespace face_tiling after the contact equation solver.
namespace contact_groups {

using contact_events::Feature;
using contact_events::Kind;
using contact_events::Relation;
using contact_events::Rotation;

// A line keeps its physical face ID. Arc spans sharing a centre on the
// same piece use one ID; their own span, radius and side still validate fit.
static vector<size_t> feature_ids(const vector<ContactPrimitive>& primitives) {
    map<pair<double,double>,size_t> centers;
    vector<size_t> ids;
    ids.reserve(primitives.size());
    for (size_t i=0;i<primitives.size();++i) {
        const auto feature=contact_events::describe(primitives[i]);
        ids.push_back(feature.line ? i :
            centers.try_emplace(pair{feature.center.x,feature.center.y},i).first->second);
    }
    return ids;
}

// An open gap follows the same sided contact as a zero gap. Project the
// prospective contact point onto the finite side before accepting it.
static optional<double> gap(const Relation& r,const Feature& m,const Feature& f,
                            Rotation turn,Vec2 origin) {
    using contact_events::within_arc;
    using contact_events::within_segment;
    const auto local=[&](Vec2 p){return unrotate_vec2(p-origin,turn.c,turn.s);};
    if (r.kind==Kind::line_line) {
        const Vec2 n=f.line->normal;
        const Vec2 a=origin+turn.apply(m.line->p0),b=origin+turn.apply(m.line->p1);
        const double ga=dot2(n,a)-f.line->offset,gb=dot2(n,b)-f.line->offset;
        if (dot2(n,turn.apply(m.line->normal))>=0.) return nullopt;
        if (abs(ga-gb)<=2e-6) {
            const Vec2 tangent=perp_left(n);
            const auto u=minmax({dot2(tangent,a),dot2(tangent,b)});
            const auto v=minmax({dot2(tangent,f.line->p0),dot2(tangent,f.line->p1)});
            if (min(u.second,v.second)<max(u.first,v.first)-1e-6) return nullopt;
        } else if (!within_segment(ga<gb ? a : b,*f.line)) return nullopt;
        return min(ga,gb);
    }
    if (r.kind==Kind::arc_line) {
        const Vec2 radial=f.line->normal*(-m.side);
        const Vec2 point=origin+turn.apply(m.center)+radial*m.radius;
        if (!within_arc(m,unrotate_vec2(radial,turn.c,turn.s)) || !within_segment(point,*f.line))
            return nullopt;
        return dot2(f.line->normal,point)-f.line->offset;
    }
    if (r.kind==Kind::line_arc) {
        const Vec2 radial=turn.apply(m.line->normal)*(-f.side);
        const Vec2 p=local(f.center+radial*f.radius);
        if (!within_arc(f,radial) || !within_segment(p,*m.line)) return nullopt;
        return dot2(m.line->normal,p)-m.line->offset;
    }
    const Vec2 delta=f.center-origin-turn.apply(m.center);
    const double distance=len2(delta);
    if (distance<=geometric_epsilon) return nullopt;
    const Vec2 radial=delta*(copysign(1.,r.signed_radius)/distance);
    if (!within_arc(m,unrotate_vec2(radial,turn.c,turn.s)) ||
        !within_arc(f,radial*(m.side==f.side ? -1. : 1.))) return nullopt;
    return contact_events::radial_gap(distance,r.signed_radius,m.side);
}

// The closest point on a collision-free slide is an interval boundary,
// a contact root or a distance extremum. Finite face/span ends add bounds.
static void slide_events(const Relation& r,const Feature& m,const Feature& f,
                         Rotation turn,Vec2 offset,Vec2 direction,vector<double>& out) {
    const auto q=contact_events::locus(r,m,f,turn);
    const auto finite_line=[&](Vec2 point,Vec2 velocity,Vec2 a,Vec2 b) {
        const Vec2 edge=b-a;
        const double rate=dot2(edge,velocity);
        if (abs(rate)<1e-12) return;
        out.push_back(dot2(edge,a-point)/rate);
        out.push_back(dot2(edge,b-point)/rate);
    };
    const auto moving_segment=[&](Vec2 fixed_point) {
        finite_line(fixed_point,direction*-1.,offset+turn.apply(m.line->p0),
                    offset+turn.apply(m.line->p1));
    };
    if (q.kind==ContactLocus::Kind::Line) {
        const double rate=dot2(q.normal,direction);
        if (abs(rate)>=1e-12) out.push_back((q.offset-dot2(q.normal,offset))/rate);
        switch (r.kind) {
            case Kind::line_line:
                for (Vec2 p : {m.line->p0,m.line->p1})
                    finite_line(offset+turn.apply(p),direction,f.line->p0,f.line->p1);
                moving_segment(f.line->p0);
                moving_segment(f.line->p1);
                break;
            case Kind::arc_line:
                finite_line(offset+turn.apply(m.center)-f.line->normal*r.signed_radius,
                            direction,f.line->p0,f.line->p1);
                break;
            case Kind::line_arc:
                moving_segment(f.center-turn.apply(m.line->normal)*r.signed_radius);
                break;
            case Kind::arc_arc: break;
        }
        return;
    }
    out.push_back(dot2(q.center-offset,direction));
    const Vec2 normal=perp_left(direction);
    for (const auto p : solve_contact_loci(ContactLocus::line(normal,dot2(normal,offset)),q))
        out.push_back(dot2(p-offset,direction));
    const auto arc_ends=[&](const ArcContact* arc,Rotation rotation) {
        if (!arc) return;
        for (double a : {arc->start_angle,arc->start_angle+arc->sweep}) {
            const Vec2 ray=rotation.apply({cos(a),sin(a)});
            const double det=cross2(direction,ray);
            if (abs(det)>=1e-12) out.push_back(cross2(q.center-offset,ray)/det);
        }
    };
    arc_ends(m.arc,turn);
    arc_ends(f.arc,{});
}

using Number=tuple<size_t,size_t,int,int>;
using GroupKey=tuple<size_t,size_t,vector<Number>>;
using Score=tuple<int,double,double,double>;

static constexpr double contact_epsilon=2e-6;

struct Representative {
    Score score;
    Tile tile;
};

using Support=pair<size_t,size_t>;

struct Workspace {
    map<GroupKey,Representative> groups;
    set<Support> resolved_supports;
    map<Support,pair<GroupKey,Representative>> fallbacks;
};

} // namespace contact_groups
