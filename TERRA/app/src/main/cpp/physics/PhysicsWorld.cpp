#include "PhysicsWorld.h"
#include <algorithm>
#include <mutex>
namespace terra {
static AABB boundsOf(const Vec3& p, const Collider& c) {
    Vec3 h = c.shape == Shape::Sphere ? Vec3(c.sphere.radius, c.sphere.radius, c.sphere.radius) : c.half;
    return {p - h, p + h};
}
static bool sphereBox(Vec3 c, float r, Vec3 bc, Vec3 h, Vec3& n, float& depth) { // n: sphere -> box
    Vec3 mn = bc - h, mx = bc + h;
    Vec3 q(std::clamp(c.x, mn.x, mx.x), std::clamp(c.y, mn.y, mx.y), std::clamp(c.z, mn.z, mx.z));
    Vec3 d = q - c; float l2 = lengthSq(d);
    if (l2 > 1e-10f) {
        if (l2 >= r * r) return false;
        float l = std::sqrt(l2); n = d * (1.f / l); depth = r - l; return true;
    }
    Vec3 rel = c - bc; float px = h.x - std::fabs(rel.x), py = h.y - std::fabs(rel.y), pz = h.z - std::fabs(rel.z);
    Vec3 out;
    if (px <= py && px <= pz) { out = Vec3(rel.x < 0 ? -1.f : 1.f, 0, 0); depth = px + r; }
    else if (py <= pz) { out = Vec3(0, rel.y < 0 ? -1.f : 1.f, 0); depth = py + r; }
    else { out = Vec3(0, 0, rel.z < 0 ? -1.f : 1.f); depth = pz + r; }
    n = -out; return true;
}
bool PhysicsWorld::narrow(const Body& A, const Body& B, Vec3& n, float& depth) {
    const Collider &ca = *A.c, &cb = *B.c; Vec3 pa = A.t->pos, pb = B.t->pos;
    if (ca.shape == Shape::Sphere && cb.shape == Shape::Sphere) {
        Vec3 d = pb - pa; float r = ca.sphere.radius + cb.sphere.radius, l2 = lengthSq(d);
        if (l2 >= r * r) return false;
        float l = std::sqrt(l2); n = l > 1e-6f ? d * (1.f / l) : Vec3(0, 1, 0); depth = r - l; return true;
    }
    if (ca.shape == Shape::Sphere) return sphereBox(pa, ca.sphere.radius, pb, cb.half, n, depth);
    if (cb.shape == Shape::Sphere) { bool h = sphereBox(pb, cb.sphere.radius, pa, ca.half, n, depth); n = -n; return h; }
    float ox = std::min(A.box.max.x, B.box.max.x) - std::max(A.box.min.x, B.box.min.x);
    float oy = std::min(A.box.max.y, B.box.max.y) - std::max(A.box.min.y, B.box.min.y);
    float oz = std::min(A.box.max.z, B.box.max.z) - std::max(A.box.min.z, B.box.min.z);
    if (ox <= 0 || oy <= 0 || oz <= 0) return false;
    Vec3 d = pb - pa;
    if (ox <= oy && ox <= oz) { n = Vec3(d.x < 0 ? -1.f : 1.f, 0, 0); depth = ox; }
    else if (oy <= oz) { n = Vec3(0, d.y < 0 ? -1.f : 1.f, 0); depth = oy; }
    else { n = Vec3(0, 0, d.z < 0 ? -1.f : 1.f); depth = oz; }
    return true;
}
void PhysicsWorld::step(ecs::World& w, JobSystem& js, float dt) {
    bodies_.clear();
    w.each<ecs::Transform, RigidBody, Collider>([&](ecs::Entity e, ecs::Transform& t, RigidBody& rb, Collider& c) {
        bodies_.push_back({e, &t, &rb, &c, {}});
    });
    const size_t n = bodies_.size();
    // 1) parallel integration + bounds
    js.parallelFor(n, 64, [&](size_t b, size_t e) {
        for (size_t i = b; i < e; ++i) {
            Body& B = bodies_[i]; RigidBody& r = *B.rb; ecs::Transform& t = *B.t;
            if (!r.isStatic) {
                Vec3 a = r.acceleration + r.force * r.invMass;
                if (r.useGravity) a = a + gravity;
                r.velocity = (r.velocity + a * dt) * 0.9995f;
                t.pos = t.pos + r.velocity * dt;
                r.force = Vec3();
                Vec3 wv = r.angularVelocity;
                if (lengthSq(wv) > 1e-8f) {
                    Quat dq = Quat(wv.x, wv.y, wv.z, 0) * t.rot;
                    t.rot = normalize(Quat(t.rot.x + .5f * dt * dq.x, t.rot.y + .5f * dt * dq.y, t.rot.z + .5f * dt * dq.z, t.rot.w + .5f * dt * dq.w));
                }
            }
            B.box = boundsOf(t.pos, *B.c);
        }
    });
    // 2) broad phase: sweep & prune on X
    order_.resize(n); for (size_t i = 0; i < n; ++i) order_[i] = (uint32_t)i;
    std::sort(order_.begin(), order_.end(), [&](uint32_t a, uint32_t b) { return bodies_[a].box.min.x < bodies_[b].box.min.x; });
    pairs_.clear();
    for (size_t i = 0; i < n; ++i) {
        const Body& A = bodies_[order_[i]];
        for (size_t j = i + 1; j < n; ++j) {
            const Body& B = bodies_[order_[j]];
            if (B.box.min.x > A.box.max.x) break;
            if (A.rb->isStatic && B.rb->isStatic) continue;
            if (A.box.overlaps(B.box)) pairs_.emplace_back(order_[i], order_[j]);
        }
    }
    // 3) parallel narrow phase
    contacts_.clear(); std::mutex mu;
    js.parallelFor(pairs_.size(), 32, [&](size_t b, size_t e) {
        std::vector<Contact> local;
        for (size_t i = b; i < e; ++i) {
            Vec3 nrm; float depth;
            if (narrow(bodies_[pairs_[i].first], bodies_[pairs_[i].second], nrm, depth))
                local.push_back({pairs_[i].first, pairs_[i].second, nrm, depth});
        }
        std::lock_guard<std::mutex> l(mu); contacts_.insert(contacts_.end(), local.begin(), local.end());
    });
    // 4) impulse-based resolution
    for (int it = 0; it < iterations; ++it) {
        for (const Contact& c : contacts_) {
            RigidBody &ra = *bodies_[c.a].rb, &rb = *bodies_[c.b].rb;
            float ia = ra.isStatic ? 0.f : ra.invMass, ib = rb.isStatic ? 0.f : rb.invMass, is = ia + ib;
            if (is <= 0.f) continue;
            Vec3 rv = rb.velocity - ra.velocity; float vn = dot(rv, c.n);
            if (vn > 0.f) continue;
            float e = std::min(ra.restitution, rb.restitution); if (vn > -0.6f) e = 0.f;
            float j = -(1.f + e) * vn / is;
            ra.velocity = ra.velocity - c.n * (j * ia); rb.velocity = rb.velocity + c.n * (j * ib);
            rv = rb.velocity - ra.velocity;
            Vec3 tv = rv - c.n * dot(rv, c.n); float tl = length(tv);
            if (tl > 1e-5f) {
                Vec3 t = tv * (1.f / tl);
                float mu = std::sqrt(ra.friction * rb.friction);
                float jt = std::clamp(-dot(rv, t) / is, -mu * j, mu * j);
                ra.velocity = ra.velocity - t * (jt * ia); rb.velocity = rb.velocity + t * (jt * ib);
            }
        }
    }
    for (const Contact& c : contacts_) { // positional correction
        RigidBody &ra = *bodies_[c.a].rb, &rb = *bodies_[c.b].rb;
        float ia = ra.isStatic ? 0.f : ra.invMass, ib = rb.isStatic ? 0.f : rb.invMass, is = ia + ib;
        if (is <= 0.f) continue;
        Vec3 corr = c.n * (std::max(c.depth - 0.005f, 0.f) / is * 0.5f);
        if (!ra.isStatic) bodies_[c.a].t->pos = bodies_[c.a].t->pos - corr * ia;
        if (!rb.isStatic) bodies_[c.b].t->pos = bodies_[c.b].t->pos + corr * ib;
    }
    // spin spheres from their ground velocity (rolling look)
    for (Body& B : bodies_)
        if (!B.rb->isStatic && B.c->shape == Shape::Sphere)
            B.rb->angularVelocity = cross(Vec3(0, 1, 0), B.rb->velocity) * (0.8f / B.c->sphere.radius);
}
RaycastHit PhysicsWorld::raycast(ecs::World& w, const Ray& ray, float maxT) {
    RaycastHit best; best.t = maxT;
    w.each<ecs::Transform, Collider>([&](ecs::Entity e, ecs::Transform& t, Collider& c) {
        float tt; Vec3 n;
        bool h = false;
        if (c.shape == Shape::Sphere) { h = rayVsSphere(ray, t.pos, c.sphere.radius, tt); if (h) n = normalize(ray.origin + ray.dir * tt - t.pos); }
        else h = rayVsAABB(ray, t.pos - c.half, t.pos + c.half, tt, n);
        if (h && tt < best.t) { best.hit = true; best.t = tt; best.entity = e; best.normal = n; best.point = ray.origin + ray.dir * tt; }
    });
    return best;
}
}
