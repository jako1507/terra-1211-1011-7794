#pragma once
#include <cstdint>
#include "../math/TerraMath.h"
namespace terra {
struct AABB {
    Vec3 min, max;
    bool overlaps(const AABB& o) const {
        return min.x <= o.max.x && max.x >= o.min.x && min.y <= o.max.y && max.y >= o.min.y && min.z <= o.max.z && max.z >= o.min.z;
    }
};
struct SphereCollider { float radius = 0.5f; };
struct OBB { Vec3 center, half{0.5f, 0.5f, 0.5f}; Quat rot; };
enum class Shape : uint8_t { Sphere, Box };
struct Collider { Shape shape = Shape::Sphere; SphereCollider sphere; Vec3 half{0.5f, 0.5f, 0.5f}; };
}
