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

[numthreads(64,1,1)]
void main(uint3 id : SV_DispatchThreadID) {
    uint count,stride;
    jobs.GetDimensions(count,stride);
    const uint index=id.x/32,lane=id.x%32;
    if (index>=count) return;
    const uint4 job=jobs[index];
    const uint address=id.x*72;
    if (lane>=job.w) {
        result.Store(address,0);
        return;
    }
    uint line_i=job.x,line_j=job.y,line_k;
    if (job.x&0x80000000u) {
        // Fully screened triples are packed as arbitrary (i,j,k) triples in
        // the index buffer. This removes the old requirement that a batch
        // share the same i,j and contiguous k range.
        const uint base=(job.x&0x7fffffffu)+lane*3u;
        line_i=indices.Load(base*4);
        line_j=indices.Load((base+1)*4);
        line_k=indices.Load((base+2)*4);
    } else if (job.z&0x80000000u) {
        line_k=indices.Load(((job.z&0x7fffffffu)+lane)*4);
    } else {
        line_k=job.z+lane;
    }
    const Line line_a=load_line(line_i);
    const Line line_b=load_line(line_j);
    const Line line_c=load_line(line_k);
    const Equation q=make_equation(line_a,line_b,line_c);
    if (q.determinant==0.0L) {
        result.Store(address,0);
        return;
    }
    uint flags=q.reverseFrame<<8;
    const double guard=q.scale*1e-13L;
    double coefficients[5];
    [loop] for (uint chart=0;chart<2;++chart) {
        chart_coefficients(q,chart,coefficients);
        Polynomial poly={coefficients[0],coefficients[1],coefficients[2],coefficients[3],coefficients[4]};
        Roots roots=solve_chart(poly,guard);
        roots=filter_roots_by_center(roots,line_a,line_b,line_c);
        [loop] for (uint i=0;i<roots.count;++i)
            store_double(address+8+chart*32+i*8,root_at(roots,i));
        flags|=roots.count<<(chart*4);
        flags|=roots.uncertain<<9;
    }
    result.Store(address,flags);
}
