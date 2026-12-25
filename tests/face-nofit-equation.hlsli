ByteAddressBuffer geometry : register(t0);
ByteAddressBuffer indices : register(t1);
StructuredBuffer<uint4> jobs : register(t2);
RWByteAddressBuffer result : register(u0);

struct Line {
    double x, y, base, cosine, fixedSine;
    uint rotates;
};

struct Equation {
    double a, b, c, d, e, f;
    double determinant, scale;
    uint reverseFrame;
};

double load_double(uint address) {
    uint2 bits = geometry.Load2(address);
    return asdouble(bits.x, bits.y);
}

Line load_line(uint i) {
    uint address = i * 48;
    Line support;
    support.x = load_double(address);
    support.y = load_double(address + 8);
    support.base = load_double(address + 16);
    support.cosine = load_double(address + 24);
    support.fixedSine = load_double(address + 32);
    support.rotates = geometry.Load(address + 40);
    return support;
}

Equation make_equation(Line a, Line b, Line c) {
    if (a.rotates != b.rotates) {
        if (a.rotates == c.rotates) {
            Line save = b;
            b = c;
            c = save;
        } else {
            Line save = a;
            a = c;
            c = save;
        }
    }
    const uint moves = a.rotates ^ c.rotates;
    precise double det = a.x * b.y - a.y * b.x;
    const double sine = moves ? -c.fixedSine : c.fixedSine;
    const double x0 = a.base * b.y - b.base * a.y, y0 = a.x * b.base - b.x * a.base;
    const double x1 = a.cosine * b.y - b.cosine * a.y, y1 = a.x * b.cosine - b.x * a.cosine;
    const double x2 = a.fixedSine * b.y - b.fixedSine * a.y, y2 = a.x * b.fixedSine - b.x * a.fixedSine;
    const double ux0 = moves ? 0.0L : c.x, uy0 = moves ? 0.0L : c.y;
    const double ux1 = moves ? c.x : 0.0L, uy1 = moves ? c.y : 0.0L;
    const double ux2 = moves ? -c.y : 0.0L, uy2 = moves ? c.x : 0.0L;
    Equation q;
    q.a = ux0 * x0 + uy0 * y0 - det * c.base;
    q.b = ux0 * x1 + ux1 * x0 + uy0 * y1 + uy1 * y0 - det * c.cosine;
    q.c = ux0 * x2 + ux2 * x0 + uy0 * y2 + uy2 * y0 - det * sine;
    q.d = ux1 * x1 + uy1 * y1;
    q.e = ux1 * x2 + ux2 * x1 + uy1 * y2 + uy2 * y1;
    q.f = ux2 * x2 + uy2 * y2;
    q.scale = 1.0L + abs(a.base) + abs(a.cosine) + abs(a.fixedSine) + abs(b.base) + abs(b.cosine) +
              abs(b.fixedSine) + abs(c.base) + abs(c.cosine) + abs(c.fixedSine);
    q.determinant = det;
    q.reverseFrame = a.rotates;
    return q;
}

// Bernstein coefficients bound the quartic on 0 <= t <= 1. Test the
// reflected polynomial separately to cover the negative half of the chart.
bool strict_half_sign(double p0, double p1, double p2, double p3, double p4, double guard) {
    const double b0 = p0, b1 = p0 + 0.25L * p1;
    const double b2 = p0 + 0.5L * p1 + p2 * 0.16666666666666667L;
    const double b3 = p0 + 0.75L * p1 + 0.5L * p2 + 0.25L * p3, b4 = p0 + p1 + p2 + p3 + p4;
    return min(min(b0, b1), min(b2, min(b3, b4))) > guard || max(max(b0, b1), max(b2, max(b3, b4))) < -guard;
}

bool no_chart_root(double p0, double p1, double p2, double p3, double p4, double guard) {
    return strict_half_sign(p0, p1, p2, p3, p4, guard) && strict_half_sign(p0, -p1, p2, -p3, p4, guard);
}

void chart_coefficients(Equation q, uint chart, out double poly[5]) {
    const double b = chart ? -q.b : q.b, c = chart ? -q.c : q.c;
    poly[0] = q.a + b + q.d;
    poly[1] = 2.0L * (c + q.e);
    poly[2] = 2.0L * q.a - 2.0L * q.d + 4.0L * q.f;
    poly[3] = 2.0L * (c - q.e);
    poly[4] = q.a - b + q.d;
}
