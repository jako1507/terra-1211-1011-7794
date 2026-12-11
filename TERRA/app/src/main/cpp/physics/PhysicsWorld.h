#pragma once
#include <vector>
#include "../core/JobSystem.h"
#include "../ecs/ECS.h"
#include "Collider.h"
#include "RigidBody.h"
#include "Raycast.h"
namespace terra {
struct Contact { uint32_t a, b; Vec3 n; float depth; }; // n points from a to b
class PhysicsWorld {
public:
    Vec3 gravity{0, -9.81f, 0};
    int iterations = 6;
    void step(ecs::World& w, JobSystem& js, float dt);
    RaycastHit raycast(ecs::World& w, const Ray& ray, float maxT = 1000.f);
private:
    struct Body { ecs::Entity e; ecs::Transform* t; RigidBody* rb; Collider* c; AABB box; };
    static bool narrow(const Body& A, const Body& B, Vec3& n, float& depth);
    std::vector<Body> bodies_;
    std::vector<uint32_t> order_;
    std::vector<std::pair<uint32_t, uint32_t>> pairs_;
    std::vector<Contact> contacts_;
};
}
