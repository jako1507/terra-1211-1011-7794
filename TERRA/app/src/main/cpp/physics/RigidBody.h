#pragma once
#include "../math/TerraMath.h"
namespace terra {
struct RigidBody {
    float mass = 1.f, invMass = 1.f, restitution = 0.4f, friction = 0.5f;
    Vec3 velocity, acceleration, angularVelocity, force;
    bool useGravity = true, isStatic = false;
    void setMass(float m) { mass = m; invMass = m > 0.f ? 1.f / m : 0.f; }
    void makeStatic() { isStatic = true; mass = 0; invMass = 0; useGravity = false; }
};
}
