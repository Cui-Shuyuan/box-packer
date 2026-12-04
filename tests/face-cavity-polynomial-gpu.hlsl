// Evaluate the two fitted boundaries of each material interval.
ByteAddressBuffer profiles : register(t0);
ByteAddressBuffer points : register(t1);
StructuredBuffer<uint4> jobs : register(t2);
RWByteAddressBuffer result : register(u0);

static const double guard = 0.0000001L;

double loadDouble(ByteAddressBuffer buffer, uint address) {
    const uint2 words = buffer.Load2(address);
    return asdouble(words.x, words.y);
}

double evaluate(uint curve, double u) {
    const uint degree = profiles.Load(curve + 56);
    precise double value = loadDouble(profiles, curve + degree * 8);
    [loop] for (uint i = degree; i > 0; --i)
        value = value * u + loadDouble(profiles, curve + (i - 1) * 8);
    return value;
}

[numthreads(64, 1, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    uint jobCount, stride;
    jobs.GetDimensions(jobCount, stride);
    if (id.x >= jobCount) return;
    const uint4 job = jobs[id.x];
    const uint destination = id.x * 4;
    const double x = loadDouble(points, job.z * 16), y = loadDouble(points, job.z * 16 + 8);
    if (y < loadDouble(profiles, job.x * 64) - guard ||
        y > loadDouble(profiles, (job.x + job.y - 1) * 64 + 8) + guard) {
        result.Store(destination, 0);
        return;
    }
    uint left = 0, right = job.y;
    [loop] while (left < right) {
        const uint mid = (left + right) / 2;
        if (y < loadDouble(profiles, (job.x + mid) * 64)) right = mid;
        else left = mid + 1;
    }
    if (left == 0) { result.Store(destination, 2); return; }
    const uint band = (job.x + left - 1) * 64;
    const double lowerY = loadDouble(profiles, band);
    if (y <= lowerY + guard || y >= loadDouble(profiles, band + 8) - guard) {
        result.Store(destination, 2);
        return;
    }
    precise double u = (y - lowerY) * loadDouble(profiles, band + 16);
    const uint curves = profiles.Load(band + 24) * 64, count = profiles.Load(band + 28);
    bool nearBoundary = false;
    [loop] for (uint i = 0; i < count; ++i) {
        const uint a = curves + i * 128, b = a + 64;
        const double lo = evaluate(a, u), hi = evaluate(b, u);
        const double loError = loadDouble(profiles, a + 48), hiError = loadDouble(profiles, b + 48);
        if (x > lo + loError && x < hi - hiError) { result.Store(destination, 1); return; }
        nearBoundary = nearBoundary || (x >= lo - loError && x <= hi + hiError);
    }
    result.Store(destination, nearBoundary ? 2 : 0);
}
