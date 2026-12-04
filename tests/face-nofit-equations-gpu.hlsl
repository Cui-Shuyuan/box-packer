#include "face-nofit-equation.hlsli"
groupshared uint masks[2];

bool possible_event(Line a,Line b,Line c) {
    const Equation q=make_equation(a,b,c);
    if (q.determinant==0.0L) return true;
    const double guard=q.scale*1e-11L;
    double poly[5];
    [unroll] for (uint chart=0;chart<2;++chart) {
        chart_coefficients(q,chart,poly);
        if (!no_chart_root(poly[0],poly[1],poly[2],poly[3],poly[4],guard)) return true;
    }
    return false;
}

[numthreads(64,1,1)]
void main(uint3 id : SV_DispatchThreadID,uint local : SV_GroupIndex) {
    const uint index=id.x/32,lane=id.x%32,mask_index=local/32;
    if (!lane) masks[mask_index]=0;
    GroupMemoryBarrierWithGroupSync();
    uint count,stride;
    jobs.GetDimensions(count,stride);
    if (index<count) {
        const uint4 job=jobs[index];
        if (lane<job.w && possible_event(load_line(job.x),load_line(job.y),load_line(job.z+lane)))
            InterlockedOr(masks[mask_index],1u<<lane);
    }
    GroupMemoryBarrierWithGroupSync();
    if (index<count && !lane) result.Store(index*4,masks[mask_index]);
}
