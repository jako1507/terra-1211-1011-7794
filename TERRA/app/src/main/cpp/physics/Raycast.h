#pragma once
#include <algorithm>
#include <cstdint>
#include "../math/TerraMath.h"
namespace terra {
struct Ray { Vec3 origin, dir; };
struct RaycastHit { bool hit = false; float t = 0; Vec3 point, normal; uint32_t entity = ~0u; };
inline bool rayVsSphere(const Ray& r, Vec3 c, float rad, float& t) {
    Vec3 oc = r.origin - c; float b = dot(oc, r.dir), cc = dot(oc, oc) - rad * rad, d = b * b - cc;
    if (d < 0) return false;
    float s = std::sqrt(d); t = -b - s; if (t < 0) t = -b + s;
    return t >= 0;
}
inline bool rayVsAABB(const Ray& r, Vec3 mn, Vec3 mx, float& tOut, Vec3& n) {
    const float o[3] = {r.origin.x, r.origin.y, r.origin.z}, d[3] = {r.dir.x, r.dir.y, r.dir.z};
    const float lo[3] = {mn.x, mn.y, mn.z}, hi[3] = {mx.x, mx.y, mx.z};
    float t0 = 0, t1 = 1e30f; int axis = -1; float sgn = 0;
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(d[i]) < 1e-9f) { if (o[i] < lo[i] || o[i] > hi[i]) return false; continue; }
        float a = (lo[i] - o[i]) / d[i], b = (hi[i] - o[i]) / d[i], s = -1.f;
        if (a > b) { std::swap(a, b); s = 1.f; }
        if (a > t0) { t0 = a; axis = i; sgn = s; }
        t1 = std::min(t1, b);
        if (t0 > t1) return false;
    }
    tOut = t0; float nn[3] = {0, 0, 0}; if (axis >= 0) nn[axis] = sgn;
    n = Vec3(nn[0], nn[1], nn[2]);
    return true;
}
}
