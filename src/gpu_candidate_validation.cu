// Optional batched GPU collision validation for floating candidates.
//
// Design:
//   * CPU solver threads submit small candidate-obstacle requests.
//   * One GPU service thread aggregates requests into one kernel launch.
//   * Each pair is checked by the same two exact predicates used by CPU
//     validation: SAT for convex outer polygons and a slab sweep for general
//     polygons with concavity/holes.
//   * Unsupported/error requests return to the caller, which runs the
//     unchanged exact CPU fallback.
#include "gpu_candidate_validation.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <vector>

#include <cuda_runtime.h>

namespace gpu_validation {
namespace {

constexpr double kGeomEps = 1e-7;
constexpr int kMaxEdgesPerPolygon = 256;        // current inputs max out at 199
constexpr int kMaxLevelsPerPair = 2*2*kMaxEdgesPerPolygon;
constexpr int kBlockSize = 128;

struct DevPolygon {
    int first_ring=0;
    int ring_count=0;
    int complex_polygon=0;
    double min_x=0, max_x=0, min_y=0, max_y=0;
};

struct DevRing {
    int vertex_start=0;
    int vertex_count=0;
};

struct DevPair {
    int request=0;
    int polygon_a=0;
    int polygon_b=0;
};

struct Job {
    PolygonView candidate;
    std::vector<PolygonView> obstacles;
    Outcome outcome=Outcome::error;
    std::string error;
    bool ready=false;
};

struct Counters {
    uint64_t checks=0, accepted=0, collisions=0, unsupported=0, errors=0;
    uint64_t batches=0, batch_jobs_total=0, pair_checks=0, polygons_total=0;
    uint64_t h2d_bytes=0, d2h_bytes=0;
    double host_pack_sec=0, h2d_sec=0, kernel_sec=0, d2h_sec=0, wait_sec=0;
    uint64_t max_batch_jobs=0, max_batch_pairs=0, fallback_cpu_checks=0;
    uint64_t small_batch_fallbacks=0, fallback_batches=0;
};

struct Service {
    std::mutex mu;
    std::condition_variable queue_cv;
    std::condition_variable done_cv;
    std::vector<std::shared_ptr<Job>> queue;
    std::thread worker;
    bool started=false;
    bool stop=false;
    bool init_ok=false;
    std::string init_error;
    std::string device_name;
    int capability_major=0, capability_minor=0, driver_version=0, runtime_version=0;
    int max_batch_jobs=256;
    int batch_window_us=200;
    size_t min_batch_jobs=64;
    size_t min_batch_pairs=2048;
    size_t expected_max_batch_jobs=12;
    size_t expected_max_batch_pairs=512;
    std::atomic<bool> batch_attempts_enabled{false};
    std::ofstream batch_log;
    Counters counters;

    // GPU service-thread-only resources.
    cudaStream_t stream=nullptr;
    double2* dev_vertices=nullptr; size_t cap_vertices=0;
    DevRing* dev_rings=nullptr; size_t cap_rings=0;
    DevPolygon* dev_polygons=nullptr; size_t cap_polygons=0;
    DevPair* dev_pairs=nullptr; size_t cap_pairs=0;
    int* dev_collisions=nullptr; size_t cap_collisions=0;
    int* host_collisions=nullptr; size_t cap_host_collisions=0;

    ~Service() {
        {
            std::lock_guard<std::mutex> lock(mu);
            stop=true;
        }
        queue_cv.notify_all();
        if(worker.joinable()) worker.join();
        if(stream) cudaStreamSynchronize(stream);
        if(dev_vertices) cudaFree(dev_vertices);
        if(dev_rings) cudaFree(dev_rings);
        if(dev_polygons) cudaFree(dev_polygons);
        if(dev_pairs) cudaFree(dev_pairs);
        if(dev_collisions) cudaFree(dev_collisions);
        if(host_collisions) std::free(host_collisions);
        if(stream) cudaStreamDestroy(stream);
    }
};

Service& service() {
    static Service s;
    return s;
}

int env_int(const char* name,int fallback) {
    const char* v=std::getenv(name);
    if(!v || !*v) return fallback;
    char* end=nullptr;
    long parsed=std::strtol(v,&end,10);
    if(end==v || *end!='\0') return fallback;
    return static_cast<int>(parsed);
}


template<class T>
bool ensure_device(T*& ptr,size_t& capacity,size_t needed) {
    if(needed<=capacity) return true;
    size_t next=std::max<size_t>(needed, capacity ? capacity*2 : 64);
    T* replacement=nullptr;
    if(cudaMalloc(reinterpret_cast<void**>(&replacement),next*sizeof(T))!=cudaSuccess)
        return false;
    if(ptr) cudaFree(ptr);
    ptr=replacement;
    capacity=next;
    return true;
}

bool ensure_host_int(int*& ptr,size_t& capacity,size_t needed) {
    if(needed<=capacity) return true;
    int* replacement=static_cast<int*>(std::realloc(ptr,needed*sizeof(int)));
    if(!replacement) return false;
    ptr=replacement;
    capacity=needed;
    return true;
}

__device__ bool bbox_overlap_dev(const DevPolygon& a,const DevPolygon& b) {
    return a.min_x<=b.max_x && b.min_x<=a.max_x &&
           a.min_y<=b.max_y && b.min_y<=a.max_y;
}

__device__ bool convex_overlap_dev(const DevPolygon& a,const DevPolygon& b,
                                   const double2* vertices,const DevRing* rings) {
    auto separated=[&](int first_ring,int other_ring)->bool {
        const DevRing rx=rings[first_ring];
        const DevRing ry=rings[other_ring];
        for(int i=0;i<rx.vertex_count;++i) {
            const double2 p=vertices[rx.vertex_start+i];
            const double2 q=vertices[rx.vertex_start+(i+1)%rx.vertex_count];
            const double dx=q.x-p.x, dy=q.y-p.y;
            const double length=std::sqrt(dx*dx+dy*dy);
            if(length<=0.0) continue;
            const double ax=-dy/length, ay=dx/length;
            double xlo=1e300,xhi=-1e300,ylo=1e300,yhi=-1e300;
            for(int j=0;j<rx.vertex_count;++j) {
                const double2 v=vertices[rx.vertex_start+j];
                const double projection=ax*v.x+ay*v.y;
                xlo=std::min(xlo,projection); xhi=std::max(xhi,projection);
            }
            for(int j=0;j<ry.vertex_count;++j) {
                const double2 v=vertices[ry.vertex_start+j];
                const double projection=ax*v.x+ay*v.y;
                ylo=std::min(ylo,projection); yhi=std::max(yhi,projection);
            }
            if(std::min(xhi,yhi)-std::max(xlo,ylo)<=kGeomEps) return true;
        }
        return false;
    };
    return !separated(a.first_ring,b.first_ring) && !separated(b.first_ring,a.first_ring);
}

__device__ bool proper_intersection_dev(double ax,double ay,double bx,double by,
                                       double cx,double cy,double dx,double dy) {
    const double rx=bx-ax, ry=by-ay;
    const double sx=dx-cx, sy=dy-cy;
    const double den=rx*sy-ry*sx;
    if(std::fabs(den)<1e-12) return false;
    const double acx=cx-ax, acy=cy-ay;
    const double t=(acx*sy-acy*sx)/den;
    const double u=(acx*ry-acy*rx)/den;
    return t>1e-10 && t<1.0-1e-10 && u>1e-10 && u<1.0-1e-10;
}

// -1 outside, 0 boundary, +1 strictly inside one ring.
__device__ int point_in_contour_dev(double px,double py,
                                    const double2* vertices,const DevRing& ring,
                                    double tol) {
    bool inside=false;
    bool boundary=false;
    for(int i=0;i<ring.vertex_count;++i) {
        const double2 a=vertices[ring.vertex_start+i];
        const double2 b=vertices[ring.vertex_start+(i+1)%ring.vertex_count];
        const double abx=b.x-a.x, aby=b.y-a.y;
        const double apx=px-a.x, apy=py-a.y;
        const double cr=abx*apy-aby*apx;
        const double length=std::sqrt(abx*abx+aby*aby);
        if(length>0.0 && std::fabs(cr)/length<=tol &&
           (apx*abx+apy*aby)>=-tol &&
           ((px-b.x)*abx+(py-b.y)*aby)<=tol)
            boundary=true;
        if((a.y>py)!=(b.y>py)) {
            const double xint=a.x+(py-a.y)*(b.x-a.x)/(b.y-a.y);
            if(xint>px) inside=!inside;
        }
    }
    if(boundary) return 0;
    return inside?1:-1;
}

__device__ int point_in_polygon_dev(double px,double py,const DevPolygon& polygon,
                                    const double2* vertices,const DevRing* rings,
                                    double tol) {
    const int outer=point_in_contour_dev(px,py,vertices,rings[polygon.first_ring],tol);
    if(outer<0) return -1;
    if(outer==0) return 0;
    for(int h=1;h<polygon.ring_count;++h) {
        const int hole=point_in_contour_dev(px,py,vertices,rings[polygon.first_ring+h],tol);
        if(hole==0) return 0;
        if(hole>0) return -1;
    }
    return 1;
}

__device__ bool collinear_overlap_mid_dev(double ax,double ay,double bx,double by,
                                          double cx,double cy,double dx,double dy,
                                          double tol,double& mx,double& my) {
    const double rx=bx-ax, ry=by-ay;
    const double sx=dx-cx, sy=dy-cy;
    const double rl=std::sqrt(rx*rx+ry*ry);
    const double sl=std::sqrt(sx*sx+sy*sy);
    if(rl<=tol || sl<=tol) return false;
    const double den=rx*sy-ry*sx;
    if(std::fabs(den)>1e-12*rl*sl) return false;
    const double d0=std::fabs(rx*(cy-ay)-ry*(cx-ax))/rl;
    const double d1=std::fabs(rx*(dy-ay)-ry*(dx-ax))/rl;
    if(std::min(d0,d1)>tol && std::max(d0,d1)>tol) return false;
    const double u0=((cx-ax)*rx+(cy-ay)*ry)/(rl*rl);
    const double u1=((dx-ax)*rx+(dy-ay)*ry)/(rl*rl);
    const double lo=std::max(0.0,std::min(u0,u1));
    const double hi=std::min(1.0,std::max(u0,u1));
    if(hi+tol/rl<lo) return false;
    const double mid=(lo+hi)*0.5;
    mx=ax+rx*mid; my=ay+ry*mid;
    return true;
}

// Faster exact-positive-area overlap for general polygons with concavity and
// holes.  This mirrors the CPU footprint_overlap_positive predicate: proper
// edge crossings, boundary-collinear interior sampling, then vertex-in-filled-
// polygon containment checks.  It has O(Ea*Eb) work but no large local arrays.
__device__ bool general_overlap_dev(const DevPolygon& a,const DevPolygon& b,
                                    const double2* vertices,const DevRing* rings) {
    if(!bbox_overlap_dev(a,b)) return false;
    constexpr double tol=1e-7;
    for(int ra=0;ra<a.ring_count;++ra) {
        const DevRing ring_a=rings[a.first_ring+ra];
        for(int ia=0;ia<ring_a.vertex_count;++ia) {
            const double2 a0=vertices[ring_a.vertex_start+ia];
            const double2 a1=vertices[ring_a.vertex_start+(ia+1)%ring_a.vertex_count];
            const double arx=a1.x-a0.x, ary=a1.y-a0.y;
            const double arl=std::sqrt(arx*arx+ary*ary);
            for(int rb=0;rb<b.ring_count;++rb) {
                const DevRing ring_b=rings[b.first_ring+rb];
                for(int ib=0;ib<ring_b.vertex_count;++ib) {
                    const double2 b0=vertices[ring_b.vertex_start+ib];
                    const double2 b1=vertices[ring_b.vertex_start+(ib+1)%ring_b.vertex_count];
                    if(proper_intersection_dev(a0.x,a0.y,a1.x,a1.y,b0.x,b0.y,b1.x,b1.y))
                        return true;
                    double mx=0,my=0;
                    if(arl>1e-9 && collinear_overlap_mid_dev(a0.x,a0.y,a1.x,a1.y,
                                                             b0.x,b0.y,b1.x,b1.y,tol,mx,my)) {
                        const double nx=-ary/arl, ny=arx/arl;
                        if(point_in_polygon_dev(mx+nx*1e-5,my+ny*1e-5,b,vertices,rings,tol)>0)
                            return true;
                        const double brx=b1.x-b0.x, bry=b1.y-b0.y;
                        const double brl=std::sqrt(brx*brx+bry*bry);
                        if(brl>1e-9) {
                            const double snx=-bry/brl, sny=brx/brl;
                            if(point_in_polygon_dev(mx+snx*1e-5,my+sny*1e-5,a,vertices,rings,tol)>0)
                                return true;
                        }
                    }
                }
            }
        }
    }
    for(int ra=0;ra<a.ring_count;++ra) {
        const DevRing ring=rings[a.first_ring+ra];
        for(int i=0;i<ring.vertex_count;++i) {
            const double2 p=vertices[ring.vertex_start+i];
            if(point_in_polygon_dev(p.x,p.y,b,vertices,rings,tol)>0) return true;
        }
    }
    for(int rb=0;rb<b.ring_count;++rb) {
        const DevRing ring=rings[b.first_ring+rb];
        for(int i=0;i<ring.vertex_count;++i) {
            const double2 p=vertices[ring.vertex_start+i];
            if(point_in_polygon_dev(p.x,p.y,a,vertices,rings,tol)>0) return true;
        }
    }
    return false;
}

struct DevEdge {
    double low=0, high=0, x=0, slope=0;
    __device__ double at(double y) const { return x+(y-low)*slope; }
};

__device__ bool add_edges_dev(const DevPolygon& poly,const double2* vertices,
                              const DevRing* rings,DevEdge* out,int& count,
                              double* levels,int& level_count) {
    for(int r=0;r<poly.ring_count;++r) {
        const DevRing ring=rings[poly.first_ring+r];
        if(ring.vertex_count<3) return false;
        for(int i=0;i<ring.vertex_count;++i) {
            if(count>=kMaxEdgesPerPolygon || level_count+2>kMaxLevelsPerPair) return false;
            const double2 a=vertices[ring.vertex_start+i];
            const double2 b=vertices[ring.vertex_start+(i+1)%ring.vertex_count];
            double low=a.y, high=b.y;
            double ax=a.x, bx=b.x;
            if(high<low) { std::swap(low,high); std::swap(ax,bx); }
            if(high-low<=1e-10) continue;
            const double slope=(bx-ax)/(high-low);
            out[count++]={low,high,ax,slope};
            levels[level_count++]=low;
            levels[level_count++]=high;
        }
    }
    return true;
}

__device__ bool sweep_overlap_dev(const DevPolygon& a,const DevPolygon& b,
                                  const double2* vertices,const DevRing* rings) {
    if(!bbox_overlap_dev(a,b)) return false;
    DevEdge edges_a[kMaxEdgesPerPolygon];
    DevEdge edges_b[kMaxEdgesPerPolygon];
    double levels[kMaxLevelsPerPair];
    int count_a=0,count_b=0,level_count=0;
    if(!add_edges_dev(a,vertices,rings,edges_a,count_a,levels,level_count)) return true;
    if(!add_edges_dev(b,vertices,rings,edges_b,count_b,levels,level_count)) return true;

    // std::sort + std::unique equivalent for the edge y endpoints.
    for(int i=1;i<level_count;++i) {
        double value=levels[i];
        int j=i-1;
        while(j>=0 && levels[j]>value) { levels[j+1]=levels[j]; --j; }
        levels[j+1]=value;
    }
    int unique_levels=0;
    for(int i=0;i<level_count;++i)
        if(unique_levels==0 || levels[i]!=levels[unique_levels-1])
            levels[unique_levels++]=levels[i];

    int active_a[kMaxEdgesPerPolygon];
    int active_b[kMaxEdgesPerPolygon];
    for(int slab=1;slab<unique_levels;++slab) {
        const double lo=levels[slab-1], hi=levels[slab];
        if(hi-lo<=1e-10) continue;
        const double mid=(lo+hi)*0.5;
        int na=0,nb=0;
        for(int i=0;i<count_a;++i)
            if(edges_a[i].low<mid && edges_a[i].high>mid) active_a[na++]=i;
        for(int i=0;i<count_b;++i)
            if(edges_b[i].low<mid && edges_b[i].high>mid) active_b[nb++]=i;
        // Insertion sort mirrors the active-edge order; equal projections are
        // interchangeable at the measure-zero slab boundary.
        for(int i=1;i<na;++i) {
            int value=active_a[i]; const double key=edges_a[value].at(mid);
            int j=i-1;
            while(j>=0 && edges_a[active_a[j]].at(mid)>key) { active_a[j+1]=active_a[j]; --j; }
            active_a[j+1]=value;
        }
        for(int i=1;i<nb;++i) {
            int value=active_b[i]; const double key=edges_b[value].at(mid);
            int j=i-1;
            while(j>=0 && edges_b[active_b[j]].at(mid)>key) { active_b[j+1]=active_b[j]; --j; }
            active_b[j+1]=value;
        }
        for(int ia=0;ia+1<na;ia+=2) {
            const DevEdge& left_a=edges_a[active_a[ia]];
            const DevEdge& right_a=edges_a[active_a[ia+1]];
            const double a_left0=left_a.at(lo), a_left1=left_a.at(hi);
            const double a_right0=right_a.at(lo), a_right1=right_a.at(hi);
            for(int ib=0;ib+1<nb;ib+=2) {
                const DevEdge& left_b=edges_b[active_b[ib]];
                const DevEdge& right_b=edges_b[active_b[ib+1]];
                const double b_left0=left_b.at(lo), b_left1=left_b.at(hi);
                const double b_right0=right_b.at(lo), b_right1=right_b.at(hi);
                const double low=std::min(b_left0-a_right0,b_left1-a_right1);
                const double high=std::max(b_right0-a_left0,b_right1-a_left1);
                if(low < -kGeomEps && high > kGeomEps) return true;
            }
        }
    }
    return false;
}

__device__ bool polygons_collide_dev(const DevPolygon& a,const DevPolygon& b,
                                     const double2* vertices,const DevRing* rings) {
    if(!bbox_overlap_dev(a,b)) return false;
    if(!a.complex_polygon && !b.complex_polygon)
        return convex_overlap_dev(a,b,vertices,rings);
    return general_overlap_dev(a,b,vertices,rings);
}

__global__ void validate_pairs_kernel(const DevPair* pairs,int pair_count,
                                      const DevPolygon* polygons,
                                      const DevRing* rings,
                                      const double2* vertices,
                                      int* collisions) {
    const int index=blockIdx.x*blockDim.x+threadIdx.x;
    if(index>=pair_count) return;
    const DevPair pair=pairs[index];
    if(polygons_collide_dev(polygons[pair.polygon_a],polygons[pair.polygon_b],
                            vertices,rings))
        atomicExch(&collisions[pair.request],1);
}

std::string json_escape(const std::string& in) {
    std::string out;
    out.reserve(in.size()+8);
    for(char c:in) {
        switch(c) {
            case '\\': out+="\\\\"; break;
            case '"': out+="\\\""; break;
            case '\n': out+="\\n"; break;
            case '\r': out+="\\r"; break;
            case '\t': out+="\\t"; break;
            default:
                if(static_cast<unsigned char>(c)<0x20) out+='?';
                else out+=c;
        }
    }
    return out;
}

bool polygon_shape_supported(const PolygonView& polygon) {
    if(!polygon.outer_points || polygon.outer_count<3) return false;
    if(polygon.hole_count>4) return false;
    int edges=static_cast<int>(polygon.outer_count);
    for(uint32_t i=0;i<polygon.hole_count;++i) {
        if(!polygon.holes[i].points || polygon.holes[i].vertex_count<3) return false;
        edges+=static_cast<int>(polygon.holes[i].vertex_count);
    }
    return edges<=kMaxEdgesPerPolygon;
}

void append_polygon_vertices(const PolygonView& polygon,std::vector<double2>& vertices,
                             std::vector<DevRing>& rings,DevPolygon& out) {
    out.first_ring=static_cast<int>(rings.size());
    out.ring_count=1+static_cast<int>(polygon.hole_count);
    out.complex_polygon=polygon.complex ? 1 : 0;
    out.min_x=polygon.min_x; out.max_x=polygon.max_x;
    out.min_y=polygon.min_y; out.max_y=polygon.max_y;
    auto append_ring=[&](const double* points,uint32_t count) {
        DevRing ring;
        ring.vertex_start=static_cast<int>(vertices.size());
        ring.vertex_count=static_cast<int>(count);
        for(uint32_t i=0;i<count;++i)
            vertices.push_back(make_double2(points[2*i],points[2*i+1]));
        rings.push_back(ring);
    };
    append_ring(polygon.outer_points,polygon.outer_count);
    for(uint32_t i=0;i<polygon.hole_count;++i)
        append_ring(polygon.holes[i].points,polygon.holes[i].vertex_count);
}

void process_batch(std::vector<std::shared_ptr<Job>>& jobs,Service& s) {
    const auto pack_start=std::chrono::steady_clock::now();
    std::vector<double2> host_vertices;
    std::vector<DevRing> host_rings;
    std::vector<DevPolygon> host_polygons;
    std::vector<DevPair> host_pairs;
    host_vertices.reserve(1024);
    host_rings.reserve(128);
    host_polygons.reserve(128);
    host_pairs.reserve(1024);
    std::unordered_map<const double*,int> polygon_index;
    std::vector<int> request_to_polygon(jobs.size(),-1);
    std::vector<int> supported(jobs.size(),0);

    auto add_polygon=[&](const PolygonView& polygon,int& index)->bool {
        if(!polygon_shape_supported(polygon)) return false;
        auto found=polygon_index.find(polygon.outer_points);
        if(found!=polygon_index.end()) { index=found->second; return true; }
        DevPolygon dev;
        append_polygon_vertices(polygon,host_vertices,host_rings,dev);
        index=static_cast<int>(host_polygons.size());
        polygon_index.emplace(polygon.outer_points,index);
        host_polygons.push_back(dev);
        return true;
    };

    for(size_t ji=0;ji<jobs.size();++ji) {
        auto& job=*jobs[ji];
        int candidate_index=-1;
        if(!add_polygon(job.candidate,candidate_index)) {
            job.outcome=Outcome::unsupported;
            continue;
        }
        bool ok=true;
        std::vector<int> obstacle_indices;
        obstacle_indices.reserve(job.obstacles.size());
        for(const auto& obstacle:job.obstacles) {
            int obstacle_index=-1;
            if(!add_polygon(obstacle,obstacle_index)) { ok=false; break; }
            obstacle_indices.push_back(obstacle_index);
        }
        if(!ok) {
            job.outcome=Outcome::unsupported;
            continue;
        }
        request_to_polygon[ji]=candidate_index;
        supported[ji]=1;
        for(int obstacle_index:obstacle_indices)
            host_pairs.push_back(DevPair{static_cast<int>(ji),candidate_index,obstacle_index});
    }
    const auto pack_end=std::chrono::steady_clock::now();
    const double pack_sec=std::chrono::duration<double>(pack_end-pack_start).count();

    // Do not pay a kernel launch/H2D cost for tiny batches.  In the current
    // solver most calls are synchronous single-candidate validation requests;
    // those must use the unchanged CPU path.  GPU execution is reserved for
    // genuinely large aggregated batches.
    size_t supported_jobs=0;
    for(int value:supported) supported_jobs+=value?1:0;
    if(supported_jobs>0 &&
       (jobs.size()<s.min_batch_jobs || host_pairs.size()<s.min_batch_pairs)) {
        std::lock_guard<std::mutex> lock(s.mu);
        for(size_t ji=0;ji<jobs.size();++ji) {
            auto& job=*jobs[ji];
            if(supported[ji]) job.outcome=Outcome::unsupported;
            else if(job.outcome!=Outcome::unsupported) job.outcome=Outcome::unsupported;
            ++s.counters.unsupported;
            ++s.counters.small_batch_fallbacks;
        }
        ++s.counters.batches;
        ++s.counters.fallback_batches;
        s.counters.batch_jobs_total+=jobs.size();
        s.counters.host_pack_sec+=pack_sec;
        s.counters.max_batch_jobs=std::max<uint64_t>(s.counters.max_batch_jobs,jobs.size());
        s.counters.max_batch_pairs=std::max<uint64_t>(s.counters.max_batch_pairs,host_pairs.size());
        if(s.batch_log) {
            s.batch_log << "{\"jobs\":" << jobs.size()
                        << ",\"pairs\":" << host_pairs.size()
                        << ",\"host_pack_sec\":" << pack_sec
                        << ",\"fallback\":\"small_batch\",\"ok\":true}\n";
            s.batch_log.flush();
        }
        return;
    }

    int any_supported=0;
    for(int value:supported) if(value) { any_supported=1; break; }
    if(!any_supported) {
        std::lock_guard<std::mutex> lock(s.mu);
        for(auto& job:jobs) {
            if(job->outcome==Outcome::unsupported) ++s.counters.unsupported;
            else { job->outcome=Outcome::unsupported; ++s.counters.unsupported; }
        }
        s.counters.host_pack_sec+=pack_sec;
        s.counters.batch_jobs_total+=jobs.size();
        s.counters.max_batch_jobs=std::max<uint64_t>(s.counters.max_batch_jobs,jobs.size());
        return;
    }

    const size_t vertex_bytes=host_vertices.size()*sizeof(double2);
    const size_t ring_bytes=host_rings.size()*sizeof(DevRing);
    const size_t polygon_bytes=host_polygons.size()*sizeof(DevPolygon);
    const size_t pair_bytes=host_pairs.size()*sizeof(DevPair);
    const size_t collision_bytes=jobs.size()*sizeof(int);
    bool ok=ensure_device(s.dev_vertices,s.cap_vertices,host_vertices.size()) &&
            ensure_device(s.dev_rings,s.cap_rings,host_rings.size()) &&
            ensure_device(s.dev_polygons,s.cap_polygons,host_polygons.size()) &&
            ensure_device(s.dev_pairs,s.cap_pairs,host_pairs.size()) &&
            ensure_device(s.dev_collisions,s.cap_collisions,jobs.size()) &&
            ensure_host_int(s.host_collisions,s.cap_host_collisions,jobs.size());
    std::string kernel_error;
    if(!ok) kernel_error="CUDA allocation failed";
    if(ok) {
        const auto h2d_start=std::chrono::steady_clock::now();
        const cudaError_t e1=host_vertices.empty()?cudaSuccess:
            cudaMemcpyAsync(s.dev_vertices,host_vertices.data(),vertex_bytes,cudaMemcpyHostToDevice,s.stream);
        const cudaError_t e2=host_rings.empty()?cudaSuccess:
            cudaMemcpyAsync(s.dev_rings,host_rings.data(),ring_bytes,cudaMemcpyHostToDevice,s.stream);
        const cudaError_t e3=host_polygons.empty()?cudaSuccess:
            cudaMemcpyAsync(s.dev_polygons,host_polygons.data(),polygon_bytes,cudaMemcpyHostToDevice,s.stream);
        const cudaError_t e4=host_pairs.empty()?cudaSuccess:
            cudaMemcpyAsync(s.dev_pairs,host_pairs.data(),pair_bytes,cudaMemcpyHostToDevice,s.stream);
        const cudaError_t e5=cudaMemsetAsync(s.dev_collisions,0,collision_bytes,s.stream);
        const cudaError_t sync_e=cudaStreamSynchronize(s.stream);
        const auto h2d_end=std::chrono::steady_clock::now();
        if(e1!=cudaSuccess||e2!=cudaSuccess||e3!=cudaSuccess||e4!=cudaSuccess||
           e5!=cudaSuccess||sync_e!=cudaSuccess) {
            ok=false;
            kernel_error=std::string("H2D failed: ")+cudaGetErrorString(
                e1!=cudaSuccess?e1:e2!=cudaSuccess?e2:e3!=cudaSuccess?e3:
                e4!=cudaSuccess?e4:e5!=cudaSuccess?e5:sync_e);
        }
        const double h2d_sec=std::chrono::duration<double>(h2d_end-h2d_start).count();
        double kernel_sec=0.0;
        if(ok) {
            cudaEvent_t start=nullptr,end=nullptr;
            if(cudaEventCreate(&start)==cudaSuccess && cudaEventCreate(&end)==cudaSuccess) {
                cudaEventRecord(start,s.stream);
                const int blocks=(static_cast<int>(host_pairs.size())+kBlockSize-1)/kBlockSize;
                validate_pairs_kernel<<<blocks,kBlockSize,0,s.stream>>>(
                    s.dev_pairs,static_cast<int>(host_pairs.size()),s.dev_polygons,
                    s.dev_rings,s.dev_vertices,s.dev_collisions);
                cudaEventRecord(end,s.stream);
                const cudaError_t launch=cudaGetLastError();
                const cudaError_t sync=cudaStreamSynchronize(s.stream);
                if(launch!=cudaSuccess || sync!=cudaSuccess) {
                    ok=false;
                    kernel_error=std::string("kernel failed: ")+
                        cudaGetErrorString(launch!=cudaSuccess?launch:sync);
                } else {
                    float ms=0.f; cudaEventElapsedTime(&ms,start,end);
                    kernel_sec=ms*0.001;
                }
                cudaEventDestroy(start); cudaEventDestroy(end);
            } else {
                ok=false;
                kernel_error="cudaEventCreate failed";
            }
        }
        double d2h_sec=0.0;
        if(ok) {
            const auto d2h_start=std::chrono::steady_clock::now();
            const cudaError_t e=cudaMemcpyAsync(s.host_collisions,s.dev_collisions,
                collision_bytes,cudaMemcpyDeviceToHost,s.stream);
            const cudaError_t sync=cudaStreamSynchronize(s.stream);
            const auto d2h_end=std::chrono::steady_clock::now();
            d2h_sec=std::chrono::duration<double>(d2h_end-d2h_start).count();
            if(e!=cudaSuccess || sync!=cudaSuccess) {
                ok=false;
                kernel_error=std::string("D2H failed: ")+
                    cudaGetErrorString(e!=cudaSuccess?e:sync);
            }
        }
        // Publish outcomes and aggregate counters.
        std::lock_guard<std::mutex> lock(s.mu);
        for(size_t ji=0;ji<jobs.size();++ji) {
            auto& job=*jobs[ji];
            if(!supported[ji]) {
                if(job.outcome!=Outcome::unsupported) job.outcome=Outcome::unsupported;
                ++s.counters.unsupported;
            } else if(!ok) {
                job.outcome=Outcome::error;
                job.error=kernel_error;
                ++s.counters.errors;
            } else if(s.host_collisions[ji]) {
                job.outcome=Outcome::collision;
            } else {
                job.outcome=Outcome::accepted;
            }
        }
        ++s.counters.batches;
        s.counters.batch_jobs_total+=jobs.size();
        s.counters.pair_checks+=host_pairs.size();
        s.counters.polygons_total+=host_polygons.size();
        s.counters.h2d_bytes+=vertex_bytes+ring_bytes+polygon_bytes+pair_bytes;
        s.counters.d2h_bytes+=collision_bytes;
        s.counters.host_pack_sec+=pack_sec;
        s.counters.h2d_sec+=h2d_sec;
        s.counters.kernel_sec+=kernel_sec;
        s.counters.d2h_sec+=d2h_sec;
        s.counters.max_batch_jobs=std::max<uint64_t>(s.counters.max_batch_jobs,jobs.size());
        s.counters.max_batch_pairs=std::max<uint64_t>(s.counters.max_batch_pairs,host_pairs.size());
        if(s.batch_log) {
            s.batch_log << "{\"jobs\":" << jobs.size()
                        << ",\"pairs\":" << host_pairs.size()
                        << ",\"polygons\":" << host_polygons.size()
                        << ",\"host_pack_sec\":" << pack_sec
                        << ",\"h2d_bytes\":" << (vertex_bytes+ring_bytes+polygon_bytes+pair_bytes)
                        << ",\"h2d_sec\":" << h2d_sec
                        << ",\"kernel_sec\":" << kernel_sec
                        << ",\"d2h_bytes\":" << collision_bytes
                        << ",\"d2h_sec\":" << d2h_sec
                        << ",\"ok\":" << (ok?"true":"false") << "}\n";
            s.batch_log.flush();
        }
        return;
    }

    // Allocation failure: every supported request falls back to the CPU path.
    std::lock_guard<std::mutex> lock(s.mu);
    for(size_t ji=0;ji<jobs.size();++ji) {
        auto& job=*jobs[ji];
        job.outcome=Outcome::error;
        job.error=kernel_error;
        ++s.counters.errors;
    }
    ++s.counters.batches;
    s.counters.batch_jobs_total+=jobs.size();
    s.counters.host_pack_sec+=pack_sec;
    s.counters.max_batch_jobs=std::max<uint64_t>(s.counters.max_batch_jobs,jobs.size());
}

void worker_loop(Service& s) {
    for(;;) {
        std::vector<std::shared_ptr<Job>> batch;
        {
            std::unique_lock<std::mutex> lock(s.mu);
            s.queue_cv.wait(lock,[&] { return s.stop || !s.queue.empty(); });
            if(s.stop && s.queue.empty()) return;
            const auto deadline=std::chrono::steady_clock::now()+
                std::chrono::microseconds(std::max(0,s.batch_window_us));
            while(!s.stop && static_cast<int>(s.queue.size())<s.max_batch_jobs &&
                  std::chrono::steady_clock::now()<deadline) {
                s.queue_cv.wait_until(lock,deadline);
            }
            batch.swap(s.queue);
        }
        process_batch(batch,s);
        {
            std::lock_guard<std::mutex> lock(s.mu);
            for(auto& job:batch) job->ready=true;
        }
        s.done_cv.notify_all();
    }
}

bool initialize_locked(Service& s,std::string& error) {
    if(s.started) {
        error=s.init_error;
        return s.init_ok;
    }
    int device_count=0;
    cudaError_t e=cudaGetDeviceCount(&device_count);
    if(e!=cudaSuccess || device_count<=0) {
        s.started=true;
        s.init_error=std::string("CUDA device unavailable: ")+
            (e==cudaSuccess?"no devices":cudaGetErrorString(e));
        error=s.init_error;
        return false;
    }
    cudaDeviceProp prop{};
    e=cudaGetDeviceProperties(&prop,0);
    if(e!=cudaSuccess) {
        s.started=true;
        s.init_error=std::string("cudaGetDeviceProperties failed: ")+cudaGetErrorString(e);
        error=s.init_error;
        return false;
    }
    if(cudaSetDevice(0)!=cudaSuccess || cudaStreamCreateWithFlags(&s.stream,cudaStreamNonBlocking)!=cudaSuccess) {
        s.started=true;
        s.init_error="failed to create CUDA stream";
        error=s.init_error;
        return false;
    }
    s.device_name=prop.name;
    s.capability_major=prop.major;
    s.capability_minor=prop.minor;
    cudaDriverGetVersion(&s.driver_version);
    cudaRuntimeGetVersion(&s.runtime_version);
    s.max_batch_jobs=std::max(1,env_int("PACKER_GPU_MAX_BATCH_JOBS",256));
    s.batch_window_us=std::max(0,env_int("PACKER_GPU_BATCH_WINDOW_US",200));
    s.min_batch_jobs=static_cast<size_t>(std::max(1,env_int("PACKER_GPU_MIN_BATCH_JOBS",64)));
    s.min_batch_pairs=static_cast<size_t>(std::max(1,env_int("PACKER_GPU_MIN_BATCH_PAIRS",2048)));
    s.expected_max_batch_jobs=static_cast<size_t>(std::max(1,env_int("PACKER_GPU_EXPECTED_MAX_BATCH_JOBS",12)));
    s.expected_max_batch_pairs=static_cast<size_t>(std::max(1,env_int("PACKER_GPU_EXPECTED_MAX_BATCH_PAIRS",512)));
    s.batch_attempts_enabled.store(
        s.min_batch_jobs<=s.expected_max_batch_jobs &&
        s.min_batch_pairs<=s.expected_max_batch_pairs,std::memory_order_relaxed);
    const char* log_path=std::getenv("PACKER_GPU_BATCH_LOG");
    if(log_path && *log_path) {
        s.batch_log.open(log_path,std::ios::out|std::ios::trunc);
    }
    s.started=true;
    s.init_ok=true;
    s.worker=std::thread(worker_loop,std::ref(s));
    std::cout << "gpu_validation device=\"" << s.device_name << "\""
              << " capability=" << s.capability_major << "." << s.capability_minor
              << " driver_cuda=" << s.driver_version
              << " runtime_cuda=" << s.runtime_version
              << " max_batch_jobs=" << s.max_batch_jobs
              << " batch_window_us=" << s.batch_window_us
              << " min_batch_jobs=" << s.min_batch_jobs
              << " min_batch_pairs=" << s.min_batch_pairs
              << " expected_max_batch_jobs=" << s.expected_max_batch_jobs
              << " expected_max_batch_pairs=" << s.expected_max_batch_pairs
              << " batch_attempts_enabled=" << (s.batch_attempts_enabled.load()?"true":"false")
              << std::endl;
    return true;
}

} // namespace

bool initialize(std::string& error) {
    Service& s=service();
    std::lock_guard<std::mutex> lock(s.mu);
    return initialize_locked(s,error);
}

bool available() {
    Service& s=service();
    std::lock_guard<std::mutex> lock(s.mu);
    return s.init_ok;
}

bool should_attempt_batch() {
    Service& s=service();
    return s.batch_attempts_enabled.load(std::memory_order_relaxed);
}

Outcome validate_candidate(const PolygonView& candidate,
                           const PolygonView* obstacles,
                           size_t obstacle_count,
                           std::string* error) {
    Service& s=service();
    {
        std::lock_guard<std::mutex> lock(s.mu);
        if(!s.init_ok) {
            ++s.counters.checks;
            ++s.counters.unsupported;
            if(error) *error=s.init_error;
            return Outcome::unsupported;
        }
    }
    auto job=std::make_shared<Job>();
    job->candidate=candidate;
    if(obstacle_count) job->obstacles.assign(obstacles,obstacles+obstacle_count);
    const auto wait_start=std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(s.mu);
        ++s.counters.checks;
        s.queue.push_back(job);
    }
    s.queue_cv.notify_one();
    {
        std::unique_lock<std::mutex> lock(s.mu);
        s.done_cv.wait(lock,[&] { return job->ready; });
        const double elapsed=std::chrono::duration<double>(
            std::chrono::steady_clock::now()-wait_start).count();
        s.counters.wait_sec+=elapsed;
        if(job->outcome==Outcome::accepted) ++s.counters.accepted;
        else if(job->outcome==Outcome::collision) ++s.counters.collisions;
        else if(job->outcome==Outcome::unsupported) ++s.counters.unsupported;
        else ++s.counters.errors;
        if(error) *error=job->error;
        return job->outcome;
    }
}

Stats stats() {
    Service& s=service();
    std::lock_guard<std::mutex> lock(s.mu);
    Stats out;
    out.initialized=s.init_ok;
    out.device_name=s.device_name;
    out.capability_major=s.capability_major;
    out.capability_minor=s.capability_minor;
    out.driver_version=s.driver_version;
    out.runtime_version=s.runtime_version;
    out.checks=s.counters.checks;
    out.accepted=s.counters.accepted;
    out.collisions=s.counters.collisions;
    out.unsupported=s.counters.unsupported;
    out.errors=s.counters.errors;
    out.batches=s.counters.batches;
    out.batch_jobs_total=s.counters.batch_jobs_total;
    out.pair_checks=s.counters.pair_checks;
    out.polygons_total=s.counters.polygons_total;
    out.h2d_bytes=s.counters.h2d_bytes;
    out.d2h_bytes=s.counters.d2h_bytes;
    out.host_pack_sec=s.counters.host_pack_sec;
    out.h2d_sec=s.counters.h2d_sec;
    out.kernel_sec=s.counters.kernel_sec;
    out.d2h_sec=s.counters.d2h_sec;
    out.wait_sec=s.counters.wait_sec;
    out.max_batch_jobs=s.counters.max_batch_jobs;
    out.max_batch_pairs=s.counters.max_batch_pairs;
    out.fallback_cpu_checks=s.counters.fallback_cpu_checks;
    out.small_batch_fallbacks=s.counters.small_batch_fallbacks;
    out.fallback_batches=s.counters.fallback_batches;
    out.batch_attempts_enabled=s.batch_attempts_enabled.load(std::memory_order_relaxed);
    out.min_batch_jobs=s.min_batch_jobs;
    out.min_batch_pairs=s.min_batch_pairs;
    out.expected_max_batch_jobs=s.expected_max_batch_jobs;
    out.expected_max_batch_pairs=s.expected_max_batch_pairs;
    return out;
}

std::string stats_json(bool pretty) {
    const Stats s=stats();
    std::ostringstream out;
    const char* nl=pretty?"\n":"";
    const char* sp=pretty?"  ":"";
    out<<"{"<<nl
       <<sp<<"\"enabled\":true,"<<nl
       <<sp<<"\"device\":\""<<json_escape(s.device_name)<<"\","<<nl
       <<sp<<"\"capability\":\""<<s.capability_major<<"."<<s.capability_minor<<"\","<<nl
       <<sp<<"\"driver_cuda_version\":"<<s.driver_version<<","<<nl
       <<sp<<"\"runtime_cuda_version\":"<<s.runtime_version<<","<<nl
       <<sp<<"\"checks\":"<<s.checks<<","<<nl
       <<sp<<"\"accepted\":"<<s.accepted<<","<<nl
       <<sp<<"\"collisions\":"<<s.collisions<<","<<nl
       <<sp<<"\"unsupported\":"<<s.unsupported<<","<<nl
       <<sp<<"\"errors\":"<<s.errors<<","<<nl
       <<sp<<"\"batches\":"<<s.batches<<","<<nl
       <<sp<<"\"batch_jobs_total\":"<<s.batch_jobs_total<<","<<nl
       <<sp<<"\"average_batch_jobs\":"<<(s.batches?double(s.batch_jobs_total)/s.batches:0.0)<<","<<nl
       <<sp<<"\"max_batch_jobs\":"<<s.max_batch_jobs<<","<<nl
       <<sp<<"\"pair_checks\":"<<s.pair_checks<<","<<nl
       <<sp<<"\"average_pairs_per_batch\":"<<(s.batches?double(s.pair_checks)/s.batches:0.0)<<","<<nl
       <<sp<<"\"max_batch_pairs\":"<<s.max_batch_pairs<<","<<nl
       <<sp<<"\"polygons_total\":"<<s.polygons_total<<","<<nl
       <<sp<<"\"h2d_bytes\":"<<s.h2d_bytes<<","<<nl
       <<sp<<"\"d2h_bytes\":"<<s.d2h_bytes<<","<<nl
       <<sp<<"\"host_pack_sec\":"<<s.host_pack_sec<<","<<nl
       <<sp<<"\"h2d_sec\":"<<s.h2d_sec<<","<<nl
       <<sp<<"\"kernel_sec\":"<<s.kernel_sec<<","<<nl
       <<sp<<"\"d2h_sec\":"<<s.d2h_sec<<","<<nl
       <<sp<<"\"wait_sec\":"<<s.wait_sec<<","<<nl
       <<sp<<"\"fallback_cpu_checks\":"<<s.fallback_cpu_checks<<","<<nl
       <<sp<<"\"small_batch_fallbacks\":"<<s.small_batch_fallbacks<<","<<nl
       <<sp<<"\"fallback_batches\":"<<s.fallback_batches<<","<<nl
       <<sp<<"\"batch_attempts_enabled\":"<<(s.batch_attempts_enabled?"true":"false")<<","<<nl
       <<sp<<"\"min_batch_jobs\":"<<s.min_batch_jobs<<","<<nl
       <<sp<<"\"min_batch_pairs\":"<<s.min_batch_pairs<<","<<nl
       <<sp<<"\"expected_max_batch_jobs\":"<<s.expected_max_batch_jobs<<","<<nl
       <<sp<<"\"expected_max_batch_pairs\":"<<s.expected_max_batch_pairs<<nl
       <<"}";
    return out.str();
}

void record_cpu_fallback() {
    Service& s=service();
    std::lock_guard<std::mutex> lock(s.mu);
    ++s.counters.fallback_cpu_checks;
}

} // namespace gpu_validation
