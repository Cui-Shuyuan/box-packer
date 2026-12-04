// Prove separation over a full y interval, or find an interior overlap witness.
ByteAddressBuffer profiles : register(t0);
ByteAddressBuffer origins : register(t1);
StructuredBuffer<uint4> jobs : register(t2);
RWByteAddressBuffer result : register(u0);

static const double guard = 0.0000001L;

double loadDouble(ByteAddressBuffer source, uint address) {
    const uint2 words = source.Load2(address);
    return asdouble(words.x, words.y);
}

double evaluate(uint curve, double u) {
    const uint degree = profiles.Load(curve + 56);
    precise double value = loadDouble(profiles, curve + degree * 8);
    [loop] for (uint i = degree; i > 0; --i)
        value = value * u + loadDouble(profiles, curve + (i - 1) * 8);
    return value;
}

double slope(uint curve) {
    return (double)asfloat(profiles.Load(curve + 60));
}

uint compareIntervals(uint aLeft, uint bLeft, uint a, uint b, double2 origin, double lo, double hi) {
    const uint aRight = aLeft + 64, bRight = bLeft + 64;
    const double alError = loadDouble(profiles, aLeft + 48), arError = loadDouble(profiles, aRight + 48);
    const double blError = loadDouble(profiles, bLeft + 48), brError = loadDouble(profiles, bRight + 48);
    const double gapAB = slope(aRight) + slope(bLeft), gapBA = slope(bRight) + slope(aLeft);
    const double aMinY = loadDouble(profiles, a), bMinY = loadDouble(profiles, b);
    const double aScale = loadDouble(profiles, a + 16), bScale = loadDouble(profiles, b + 16);
    double2 stack[4];
    uint depths[4];
    stack[0] = double2(lo, hi);
    depths[0] = 0;
    uint todo = 1;
    bool unresolved = false;
    [loop] while (todo != 0) {
        --todo;
        const double2 limits = stack[todo];
        const uint depth = depths[todo];
        precise double mid = (limits.x + limits.y) * 0.5L;
        const double radius = (limits.y - limits.x) * 0.5L;
        precise double u = (mid - origin.y - aMinY) * aScale, v = (mid - bMinY) * bScale;
        const double al = evaluate(aLeft, u) + origin.x, ar = evaluate(aRight, u) + origin.x;
        const double bl = evaluate(bLeft, v), br = evaluate(bRight, v);
        if (ar - bl + arError + blError + gapAB * radius < -guard ||
            br - al + brError + alError + gapBA * radius < -guard) continue;
        const double innerLo = max(al + alError, bl + blError);
        const double innerHi = min(ar - arError, br - brError);
        if (innerHi - innerLo > guard) return 1;
        if (depth == 2) { unresolved = true; continue; }
        stack[todo] = double2(mid, limits.y);
        depths[todo++] = depth + 1;
        stack[todo] = double2(limits.x, mid);
        depths[todo++] = depth + 1;
    }
    return unresolved ? 2 : 0;
}

[numthreads(64, 1, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    uint count, stride;
    jobs.GetDimensions(count, stride);
    if (id.x >= count) return;
    const uint4 job = jobs[id.x];
    const double2 origin = double2(loadDouble(origins, id.x * 16), loadDouble(origins, id.x * 16 + 8));
    uint ai = 0, bi = 0;
    bool unresolved = false;
    [loop] while (ai < job.y && bi < job.w) {
        const uint a = (job.x + ai) * 64, b = (job.z + bi) * 64;
        const double aHi = loadDouble(profiles, a + 8) + origin.y, bHi = loadDouble(profiles, b + 8);
        const double lo = max(loadDouble(profiles, a) + origin.y, loadDouble(profiles, b));
        const double hi = min(aHi, bHi);
        if (hi > lo) {
            const uint aCurves = profiles.Load(a + 24) * 64, bCurves = profiles.Load(b + 24) * 64;
            const uint aCount = profiles.Load(a + 28), bCount = profiles.Load(b + 28);
            [loop] for (uint i = 0; i < aCount; ++i) {
                [loop] for (uint j = 0; j < bCount; ++j) {
                    const uint verdict = compareIntervals(aCurves + i * 128, bCurves + j * 128, a, b, origin, lo, hi);
                    if (verdict == 1) { result.Store(id.x * 4, 1); return; }
                    unresolved = unresolved || verdict == 2;
                }
            }
        }
        if (aHi <= bHi) ++ai;
        else ++bi;
    }
    result.Store(id.x * 4, unresolved ? 2 : 0);
}
