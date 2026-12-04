// One work item per precomputed interior rectangle.
ByteAddressBuffer rectangles : register(t0);
ByteAddressBuffer rotations : register(t1);
StructuredBuffer<uint4> jobs : register(t2);
RWByteAddressBuffer result : register(u0);

static const double margin = 0.00001L;

double loadDouble(ByteAddressBuffer buffer, uint address) {
    const uint2 value = buffer.Load2(address);
    return asdouble(value.x, value.y);
}

void storeDouble(uint address, double value) {
    uint2 words;
    asuint(value, words.x, words.y);
    result.Store2(address, words);
}

void consider(inout double2 best, double2 p, double a, double b, double u, double v) {
    if (p.x > 0 && p.y > 0 && p.x * p.y > best.x * best.y &&
        a * p.x + b * p.y <= u + margin && b * p.x + a * p.y <= v + margin) best = p;
}

[numthreads(64, 1, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    uint count, stride;
    jobs.GetDimensions(count, stride);
    if (id.x >= count) return;
    const uint4 job = jobs[id.x];
    const uint rect = job.x * 32;
    const uint rotation = job.y * 72;
    const double c = loadDouble(rotations, rotation), s = loadDouble(rotations, rotation + 8);
    const double a = loadDouble(rotations, rotation + 16), b = loadDouble(rotations, rotation + 24);
    const double normSquared = loadDouble(rotations, rotation + 32);
    const double halfInvA = loadDouble(rotations, rotation + 40);
    const double halfInvB = loadDouble(rotations, rotation + 48);
    const double invDiff = loadDouble(rotations, rotation + 56);
    const double invSum = loadDouble(rotations, rotation + 64);
    const double2 lo = double2(loadDouble(rectangles, rect), loadDouble(rectangles, rect + 8));
    const double2 hi = double2(loadDouble(rectangles, rect + 16), loadDouble(rectangles, rect + 24));
    const double2 halfSize = (hi - lo) * 0.5L;
    const double2 mid = (lo + hi) * 0.5L;
    precise double2 center = double2(c * mid.x - s * mid.y, s * mid.x + c * mid.y);
    precise double2 best = double2(a * halfSize.x + b * halfSize.y, b * halfSize.x + a * halfSize.y);
    if (a > 0 && b > 0) {
        const double u = halfSize.x * normSquared, v = halfSize.y * normSquared;
        const double square = min(u, v) * invSum;
        best = double2(square, square);
        if (halfInvA > 0 && halfInvB > 0) {
            consider(best, double2(u * halfInvA, u * halfInvB), a, b, u, v);
            consider(best, double2(v * halfInvB, v * halfInvA), a, b, u, v);
        }
        if (invDiff != 0) consider(best, double2((a * u - b * v) * invDiff, (a * v - b * u) * invDiff), a, b, u, v);
    }
    const double inset = 2.0L * margin * max(1.0L, invSum);
    const double2 guarded = best - double2(inset, inset);
    const uint output = id.x * 32;
    storeDouble(output, center.x - guarded.x);
    storeDouble(output + 8, center.y - guarded.y);
    storeDouble(output + 16, center.x + guarded.x);
    storeDouble(output + 24, center.y + guarded.y);
}
