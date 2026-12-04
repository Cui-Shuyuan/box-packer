#include "face-nofit-equation.hlsli"

ByteAddressBuffer free_space : register(t3);

struct Roots {
    double first,second,third,fourth;
    uint count,uncertain;
};

struct Polynomial {
    double a,b,c,d,e;
};

Roots empty_roots() {
    Roots roots;
    roots.first=roots.second=roots.third=roots.fourth=0.0L;
    roots.count=0;
    roots.uncertain=0;
    return roots;
}

double root_at(Roots roots,uint index) {
    if (index==0) return roots.first;
    if (index==1) return roots.second;
    if (index==2) return roots.third;
    return roots.fourth;
}

void append_root(inout Roots roots,double x) {
    if (roots.count!=0 && abs(x-root_at(roots,roots.count-1))<1e-12L) return;
    if (roots.count==4) {
        roots.uncertain=1;
        return;
    }
    if (roots.count==0) roots.first=x;
    else if (roots.count==1) roots.second=x;
    else if (roots.count==2) roots.third=x;
    else roots.fourth=x;
    ++roots.count;
}

double evaluate_poly(Polynomial poly,double x) {
    return (((poly.e*x+poly.d)*x+poly.c)*x+poly.b)*x+poly.a;
}

double bisect(Polynomial poly,double left,double right,bool left_negative) {
    [loop] for (int step=0;step<44;++step) {
        const double mid=0.5L*(left+right);
        if ((evaluate_poly(poly,mid)<0.0L)==left_negative) left=mid;
        else right=mid;
    }
    return 0.5L*(left+right);
}

Polynomial derivative_of(Polynomial p,int order) {
    if (order==0) return p;
    Polynomial result_poly;
    result_poly.e=0.0L;
    result_poly.d=order==1 ? 4.0L*p.e : 0.0L;
    result_poly.c=order==1 ? 3.0L*p.d : order==2 ? 12.0L*p.e : 0.0L;
    result_poly.b=order==1 ? 2.0L*p.c : order==2 ? 6.0L*p.d : 24.0L*p.e;
    result_poly.a=order==1 ? p.b : order==2 ? 2.0L*p.c : 6.0L*p.d;
    return result_poly;
}

Roots solve_chart(Polynomial poly,double guard) {
    Roots roots=empty_roots();
    if (no_chart_root(poly.a,poly.b,poly.c,poly.d,poly.e,guard)) return roots;
    const int degree=poly.e!=0.0L ? 4 : poly.d!=0.0L ? 3 : poly.c!=0.0L ? 2 : poly.b!=0.0L ? 1 : 0;
    if (degree==0) {
        roots.uncertain=abs(poly.a)<=guard ? 1u : 0u;
        return roots;
    }

    // Work up the derivative chain. Each previous root bounds one
    // monotone interval, including the extrema where a repeated root can lie.
    [loop] for (int level=1;level<=degree;++level) {
        const int order=degree-level;
        const Polynomial derivative=derivative_of(poly,order);
        Roots found=empty_roots();
        found.uncertain=roots.uncertain;
        const double error=guard*(order==0 ? 1.0L : 24.0L);
        double left=-1.0L,fleft=evaluate_poly(derivative,left);
        if (abs(fleft)<=error) {
            append_root(found,left);
            found.uncertain=1;
        }
        [loop] for (uint extremum=0;extremum<=roots.count;++extremum) {
            const double right=extremum<roots.count ? root_at(roots,extremum) : 1.0L;
            if (right<=left) continue;
            const double fright=evaluate_poly(derivative,right);
            if ((fleft<0.0L)!=(fright<0.0L))
                append_root(found,bisect(derivative,left,right,fleft<0.0L));
            if (abs(fright)<=error) {
                append_root(found,right);
                found.uncertain=1;
            }
            left=right;
            fleft=fright;
        }
        roots=found;
    }
    return roots;
}

void store_double(uint address,double value) {
    uint lo,hi;
    asuint(value,lo,hi);
    result.Store2(address,uint2(lo,hi));
}

bool root_translation(Line a,Line b,Line c,double angle,out double2 translation) {
    const double cosine=cos(angle),sine=sin(angle);
    Line lines[3]={a,b,c};
    double2 normals[3];
    double offsets[3];
    [unroll] for (uint i=0;i<3;++i) {
        Line entry=lines[i];
        if (entry.rotates) {
            normals[i]=double2(entry.x*cosine-entry.y*sine,
                               entry.x*sine+entry.y*cosine);
        } else {
            normals[i]=double2(entry.x,entry.y);
        }
        offsets[i]=entry.base+entry.cosine*cosine+entry.fixedSine*sine;
    }
    uint first=0,second=1;
    double det=normals[0].x*normals[1].y-normals[0].y*normals[1].x;
    const double det02=normals[0].x*normals[2].y-normals[0].y*normals[2].x;
    const double det12=normals[1].x*normals[2].y-normals[1].y*normals[2].x;
    if (abs(det02)>abs(det)) { first=0; second=2; det=det02; }
    if (abs(det12)>abs(det)) { first=1; second=2; det=det12; }
    if (abs(det)<1e-5L) return false;
    translation=double2(
        (offsets[first]*normals[second].y-offsets[second]*normals[first].y)/det,
        (normals[first].x*offsets[second]-normals[second].x*offsets[first])/det);
    return true;
}

bool center_maybe_free(double2 center) {
    const uint magic=free_space.Load(0);
    if (magic!=0x46535031u) return true;
    const uint nx=free_space.Load(4);
    const uint ny=free_space.Load(8);
    if (nx==0 || ny==0) return true;
    const double origin_x=asfloat(free_space.Load(12));
    const double origin_y=asfloat(free_space.Load(16));
    const double cell_size=max(1e-9,asfloat(free_space.Load(20)));
    const int x=(int)floor((center.x-origin_x)/cell_size);
    const int y=(int)floor((center.y-origin_y)/cell_size);
    if (x<0 || y<0 || x>=int(nx) || y>=int(ny)) return false;
    const uint bit=uint(y)*nx+uint(x);
    const uint word=free_space.Load(256u+(bit>>5u)*4u);
    return ((word>>(bit&31u))&1u)!=0u;
}

Roots filter_roots_by_center(Roots roots,Line a,Line b,Line c) {
    if (roots.uncertain) return roots;
    const uint magic=free_space.Load(0);
    if (magic!=0x46535031u) return roots;
    const double center_x=asfloat(free_space.Load(24));
    const double center_y=asfloat(free_space.Load(28));
    const double room_lo_x=asfloat(free_space.Load(32));
    const double room_lo_y=asfloat(free_space.Load(36));
    const double room_hi_x=asfloat(free_space.Load(40));
    const double room_hi_y=asfloat(free_space.Load(44));
    const uint outer_count=min(free_space.Load(48),16u);
    Roots filtered=empty_roots();
    [loop] for (uint i=0;i<roots.count;++i) {
        const double angle=root_at(roots,i);
        double2 q;
        if (!root_translation(a,b,c,angle,q)) {
            append_root(filtered,angle);
            continue;
        }
        const double cosine=cos(angle),sine=sin(angle);
        const double2 center_world=double2(
            q.x+cosine*center_x-sine*center_y,
            q.y+sine*center_x+cosine*center_y);
        if (!center_maybe_free(center_world)) continue;
        bool all_vertices_maybe_free=true;
        [loop] for (uint j=0;j<outer_count;++j) {
            const double vertex_x=asfloat(free_space.Load(52u+j*8u));
            const double vertex_y=asfloat(free_space.Load(56u+j*8u));
            const double2 vertex_world=double2(
                q.x+cosine*vertex_x-sine*vertex_y,
                q.y+sine*vertex_x+cosine*vertex_y);
            if (vertex_world.x<room_lo_x || vertex_world.x>room_hi_x ||
                vertex_world.y<room_lo_y || vertex_world.y>room_hi_y ||
                !center_maybe_free(vertex_world)) {
                all_vertices_maybe_free=false;
                break;
            }
        }
        if (all_vertices_maybe_free) append_root(filtered,angle);
    }
    return filtered;
}


RWByteAddressBuffer compact_counter : register(u1);

struct CompactRootRecord {
    uint ij;
    uint k_flags;
    double angle;
};

// The gate has fewer than 65,536 support lines per arrangement, so 16-bit
// line indices fit with flags in the upper half of the second word:
//   [i:16 | j:16] [k:16 | flags:16] [angle:64]
void append_root_record(uint flags,uint line_i,uint line_j,uint line_k,double angle) {
    uint index;
    compact_counter.InterlockedAdd(0u,1u,index);
    const uint address=index*16u;
    result.Store(address,(line_i&0xffffu)|((line_j&0xffffu)<<16u));
    result.Store(address+4u,(line_k&0xffffu)|((flags&0xffffu)<<16u));
    store_double(address+8u,angle);
}

[numthreads(64,1,1)]
void main(uint3 id : SV_DispatchThreadID) {
    uint count,stride;
    jobs.GetDimensions(count,stride);
    const uint index=id.x/32u;
    const uint lane=id.x%32u;
    if (index>=count) return;
    const uint4 job=jobs[index];
    if (lane>=job.w) return;
    // The compact gate always submits 32 consecutive triples from the index
    // buffer.
    if (!(job.x&0x80000000u)) return;
    const uint index_offset=job.x&0x7fffffffu;
    const uint base=index_offset+lane*3u;
    const uint line_i=indices.Load(base*4);
    const uint line_j=indices.Load((base+1)*4);
    const uint line_k=indices.Load((base+2)*4);
    const Line line_a=load_line(line_i);
    const Line line_b=load_line(line_j);
    const Line line_c=load_line(line_k);
    const Equation q=make_equation(line_a,line_b,line_c);
    if (q.determinant==0.0L) return;
    const double guard=q.scale*1e-13L;
    double coefficients[5];
    Roots charts[2];
    bool uncertain=false;
    [loop] for (uint chart_index=0;chart_index<2;++chart_index) {
        chart_coefficients(q,chart_index,coefficients);
        Polynomial poly={coefficients[0],coefficients[1],coefficients[2],coefficients[3],coefficients[4]};
        charts[chart_index]=solve_chart(poly,guard);
        uncertain=uncertain || charts[chart_index].uncertain!=0;
    }
    // CPU fallback recomputes the equation when numerical confidence is lost.
    if (uncertain) {
        append_root_record(1u,line_i,line_j,line_k,0.0L);
        return;
    }
    [loop] for (uint chart_index=0;chart_index<2;++chart_index) {
        const Roots roots=filter_roots_by_center(charts[chart_index],line_a,line_b,line_c);
        [loop] for (uint root_index=0;root_index<roots.count;++root_index)
            append_root_record(0u,line_i,line_j,line_k,root_at(roots,root_index));
    }
}
