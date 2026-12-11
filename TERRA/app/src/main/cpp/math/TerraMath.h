#pragma once
#include <arm_neon.h>
#include <cmath>
namespace terra {
struct alignas(16) Vec3 {
    union { struct { float x, y, z, w_; }; float32x4_t v; };
    Vec3() : v(vdupq_n_f32(0.f)) {}
    Vec3(float X, float Y, float Z) { const float d[4] = {X, Y, Z, 0.f}; v = vld1q_f32(d); }
    explicit Vec3(float32x4_t q) : v(q) {}
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return Vec3(vaddq_f32(a.v, b.v)); }
inline Vec3 operator-(Vec3 a, Vec3 b) { return Vec3(vsubq_f32(a.v, b.v)); }
inline Vec3 operator-(Vec3 a) { return Vec3(vnegq_f32(a.v)); }
inline Vec3 operator*(Vec3 a, float s) { return Vec3(vmulq_n_f32(a.v, s)); }
inline Vec3 operator*(float s, Vec3 a) { return a * s; }
inline float dot(Vec3 a, Vec3 b) { return vaddvq_f32(vmulq_f32(a.v, b.v)); }
inline float lengthSq(Vec3 a) { return dot(a, a); }
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 cross(Vec3 a, Vec3 b) { return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
inline Vec3 normalize(Vec3 a) { float l = length(a); return l > 1e-8f ? a * (1.f / l) : Vec3(0, 1, 0); }

struct alignas(16) Vec4 {
    union { struct { float x, y, z, w; }; float32x4_t v; };
    Vec4() : v(vdupq_n_f32(0.f)) {}
    Vec4(float X, float Y, float Z, float W) { const float d[4] = {X, Y, Z, W}; v = vld1q_f32(d); }
    explicit Vec4(float32x4_t q) : v(q) {}
};
inline Vec4 operator+(Vec4 a, Vec4 b) { return Vec4(vaddq_f32(a.v, b.v)); }
inline Vec4 operator*(Vec4 a, float s) { return Vec4(vmulq_n_f32(a.v, s)); }
inline float dot(Vec4 a, Vec4 b) { return vaddvq_f32(vmulq_f32(a.v, b.v)); }

struct Quat {
    float x = 0, y = 0, z = 0, w = 1;
    Quat() = default;
    Quat(float X, float Y, float Z, float W) : x(X), y(Y), z(Z), w(W) {}
    static Quat axisAngle(Vec3 axis, float a) { axis = normalize(axis); float s = std::sin(a * .5f); return Quat(axis.x * s, axis.y * s, axis.z * s, std::cos(a * .5f)); }
};
inline Quat operator*(const Quat& a, const Quat& b) {
    return Quat(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}
inline Quat normalize(const Quat& q) {
    float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return l > 1e-8f ? Quat(q.x / l, q.y / l, q.z / l, q.w / l) : Quat();
}
inline Vec3 rotate(const Quat& q, Vec3 v) {
    Vec3 u(q.x, q.y, q.z);
    return v + cross(u, cross(u, v) + v * q.w) * 2.f;
}

struct Mat4 {
    float32x4_t c[4]; // column-major, GL-compatible
    static Mat4 fromArray(const float* d) { Mat4 m; for (int i = 0; i < 4; ++i) m.c[i] = vld1q_f32(d + 4 * i); return m; }
    static Mat4 identity() { const float d[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1}; return fromArray(d); }
    const float* data() const { return reinterpret_cast<const float*>(c); }
    static Mat4 translate(Vec3 t) { const float d[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, t.x,t.y,t.z,1}; return fromArray(d); }
    static Mat4 scale(Vec3 s) { const float d[16] = {s.x,0,0,0, 0,s.y,0,0, 0,0,s.z,0, 0,0,0,1}; return fromArray(d); }
    static Mat4 fromQuat(const Quat& q) {
        float xx = q.x*q.x, yy = q.y*q.y, zz = q.z*q.z, xy = q.x*q.y, xz = q.x*q.z, yz = q.y*q.z, wx = q.w*q.x, wy = q.w*q.y, wz = q.w*q.z;
        const float d[16] = {1-2*(yy+zz), 2*(xy+wz), 2*(xz-wy), 0,  2*(xy-wz), 1-2*(xx+zz), 2*(yz+wx), 0,
                             2*(xz+wy), 2*(yz-wx), 1-2*(xx+yy), 0,  0,0,0,1};
        return fromArray(d);
    }
    static Mat4 perspective(float fovy, float asp, float n, float f) {
        float t = 1.f / std::tan(fovy * .5f);
        const float d[16] = {t/asp,0,0,0, 0,t,0,0, 0,0,(f+n)/(n-f),-1, 0,0,2*f*n/(n-f),0};
        return fromArray(d);
    }
    static Mat4 ortho(float l, float r, float b, float t, float n, float f) {
        const float d[16] = {2/(r-l),0,0,0, 0,2/(t-b),0,0, 0,0,-2/(f-n),0, -(r+l)/(r-l),-(t+b)/(t-b),-(f+n)/(f-n),1};
        return fromArray(d);
    }
    static Mat4 lookAt(Vec3 e, Vec3 ctr, Vec3 up) {
        Vec3 f = normalize(ctr - e), s = normalize(cross(f, up)), u = cross(s, f);
        const float d[16] = {s.x,u.x,-f.x,0, s.y,u.y,-f.y,0, s.z,u.z,-f.z,0, -dot(s,e),-dot(u,e),dot(f,e),1};
        return fromArray(d);
    }
    static Mat4 trs(Vec3 p, const Quat& q, Vec3 s) { return translate(p) * fromQuat(q) * scale(s); }
    friend Mat4 operator*(const Mat4& a, const Mat4& b) {
        Mat4 r;
        for (int j = 0; j < 4; ++j) {
            float32x4_t x = vmulq_laneq_f32(a.c[0], b.c[j], 0);
            x = vfmaq_laneq_f32(x, a.c[1], b.c[j], 1);
            x = vfmaq_laneq_f32(x, a.c[2], b.c[j], 2);
            x = vfmaq_laneq_f32(x, a.c[3], b.c[j], 3);
            r.c[j] = x;
        }
        return r;
    }
    friend Vec4 operator*(const Mat4& m, Vec4 v) {
        float32x4_t x = vmulq_laneq_f32(m.c[0], v.v, 0);
        x = vfmaq_laneq_f32(x, m.c[1], v.v, 1);
        x = vfmaq_laneq_f32(x, m.c[2], v.v, 2);
        return Vec4(vfmaq_laneq_f32(x, m.c[3], v.v, 3));
    }
};
}
