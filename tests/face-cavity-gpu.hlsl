// Each invocation intersects the occupied X ranges of one strip.
ByteAddressBuffer edges : register(t0);
ByteAddressBuffer intervals : register(t1);
StructuredBuffer<uint4> jobs : register(t2);
RWByteAddressBuffer ranges : register(u0);

static const uint maxActive = 16;
static const uint maxRanges = 16;
static const uint resultBytes = 8 + maxRanges * 16;
static const uint fallback = 0xffffffff;

double fromBits(uint2 words) {
    return asdouble(words.x, words.y);
}

uint2 toBits(double value) {
    uint2 words;
    asuint(value, words.x, words.y);
    return words;
}

double edgeAt(uint edge, double y) {
    const uint address = edge * 32;
    precise double x = fromBits(edges.Load2(address + 16)) +
        (y - fromBits(edges.Load2(address))) * fromBits(edges.Load2(address + 24));
    return x;
}

[numthreads(64, 1, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    uint jobCount, stride;
    jobs.GetDimensions(jobCount, stride);
    if (id.x >= jobCount) return;
    const uint4 job = jobs[id.x];
    const uint output = id.x * resultBytes;
    uint active[maxActive];
    double midpointX[maxActive];
    uint activeCount = 0;
    uint cursor = job.x;
    uint commonCount = 0;
    double2 common[maxRanges];
    [loop] for (uint interval = 0; interval < job.w; ++interval) {
        const uint address = (job.z + interval) * 16;
        const double lo = fromBits(intervals.Load2(address));
        const double hi = fromBits(intervals.Load2(address + 8));
        precise double mid = (lo + hi) * (double)0.5;
        uint retained = 0;
        [loop] for (uint previous = 0; previous < activeCount; ++previous) {
            const uint edge = active[previous];
            if (fromBits(edges.Load2(edge * 32 + 8)) <= mid) continue;
            active[retained] = edge;
            ++retained;
        }
        activeCount = retained;
        [loop] while (cursor < job.y) {
            const uint edge = cursor;
            if (fromBits(edges.Load2(edge * 32)) >= mid) break;
            ++cursor;
            if (fromBits(edges.Load2(edge * 32 + 8)) <= mid) continue;
            if (activeCount == maxActive) { ranges.Store(output, fallback); return; }
            active[activeCount++] = edge;
        }
        [loop] for (uint project = 0; project < activeCount; ++project)
            midpointX[project] = edgeAt(active[project], mid);
        [loop] for (uint sortIndex = 1; sortIndex < activeCount; ++sortIndex) {
            const uint edge = active[sortIndex];
            const double x = midpointX[sortIndex];
            uint at = sortIndex;
            [loop] while (at > 0) {
                if (midpointX[at - 1] <= x) break;
                active[at] = active[at - 1];
                midpointX[at] = midpointX[at - 1];
                --at;
            }
            active[at] = edge;
            midpointX[at] = x;
        }
        double2 occupied[maxActive / 2];
        uint occupiedCount = 0;
        [loop] for (uint rightIndex = 1; rightIndex < activeCount; ++rightIndex) {
            // Equal crossings can make CPU sort tie-breaking significant.
            if (midpointX[rightIndex - 1] == midpointX[rightIndex]) { ranges.Store(output, fallback); return; }
            if ((rightIndex & 1) == 0) continue;
            const uint leftEdge = active[rightIndex - 1], rightEdge = active[rightIndex];
            const double left = max(edgeAt(leftEdge, lo), edgeAt(leftEdge, hi));
            const double right = min(edgeAt(rightEdge, lo), edgeAt(rightEdge, hi));
            if (left < right) occupied[occupiedCount++] = double2(left, right);
        }
        if (interval == 0) {
            commonCount = occupiedCount;
            [loop] for (uint initial = 0; initial < commonCount; ++initial) common[initial] = occupied[initial];
        } else {
            double2 intersection[maxRanges];
            uint intersectionCount = 0;
            [loop] for (uint i = 0; i < commonCount; ++i) {
                [loop] for (uint j = 0; j < occupiedCount; ++j) {
                    const double left = max(common[i].x, occupied[j].x);
                    const double right = min(common[i].y, occupied[j].y);
                    if (left >= right) continue;
                    if (intersectionCount == maxRanges) { ranges.Store(output, fallback); return; }
                    intersection[intersectionCount++] = double2(left, right);
                }
            }
            commonCount = intersectionCount;
            [loop] for (uint merge = 0; merge < commonCount; ++merge) common[merge] = intersection[merge];
        }
        if (commonCount == 0) break;
    }
    ranges.Store(output, commonCount);
    [loop] for (uint i = 0; i < commonCount; ++i) {
        ranges.Store2(output + 8 + 16 * i, toBits(common[i].x));
        ranges.Store2(output + 16 + 16 * i, toBits(common[i].y));
    }
}
