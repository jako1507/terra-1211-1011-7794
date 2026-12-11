#pragma once
#include <cstdint>
#include <memory>
#include <vector>
#include "../math/TerraMath.h"
namespace terra::ecs {
using Entity = uint32_t;
constexpr Entity kNull = ~0u;

struct Transform { Vec3 pos; Quat rot; Vec3 scale{1, 1, 1}; };
struct Renderable { int mesh = 0; Vec3 albedo{0.8f, 0.8f, 0.8f}; float metallic = 0.f, roughness = 0.5f; };

// Sparse-set pool: dense, contiguous component storage (cache friendly iteration).
template <class T> class Pool {
public:
    std::vector<Entity> ents; std::vector<T> data; std::vector<uint32_t> sparse;
    bool has(Entity e) const { return e < sparse.size() && sparse[e] != ~0u; }
    T& add(Entity e, T v = T{}) {
        if (e >= sparse.size()) sparse.resize(e + 1, ~0u);
        sparse[e] = (uint32_t)data.size(); ents.push_back(e); data.push_back(std::move(v));
        return data.back();
    }
    T& get(Entity e) { return data[sparse[e]]; }
    void remove(Entity e) {
        uint32_t i = sparse[e], last = (uint32_t)data.size() - 1;
        data[i] = std::move(data[last]); ents[i] = ents[last]; sparse[ents[i]] = i;
        data.pop_back(); ents.pop_back(); sparse[e] = ~0u;
    }
};

class World {
    struct Base { virtual ~Base() = default; virtual void remove(Entity) = 0; };
    template <class T> struct Holder : Base {
        Pool<T> p;
        void remove(Entity e) override { if (p.has(e)) p.remove(e); }
    };
    static size_t nextId() { static size_t i = 0; return i++; }
    template <class T> static size_t typeId() { static size_t i = nextId(); return i; }
    std::vector<std::unique_ptr<Base>> pools_;
    std::vector<Entity> free_; Entity next_ = 0;
public:
    template <class T> Pool<T>& pool() {
        size_t id = typeId<T>();
        if (id >= pools_.size()) pools_.resize(id + 1);
        if (!pools_[id]) pools_[id] = std::make_unique<Holder<T>>();
        return static_cast<Holder<T>*>(pools_[id].get())->p;
    }
    Entity create() { if (!free_.empty()) { Entity e = free_.back(); free_.pop_back(); return e; } return next_++; }
    void destroy(Entity e) { for (auto& p : pools_) if (p) p->remove(e); free_.push_back(e); }
    template <class T> T& add(Entity e, T v = T{}) { return pool<T>().add(e, std::move(v)); }
    template <class T> T& get(Entity e) { return pool<T>().get(e); }
    template <class T> bool has(Entity e) { return pool<T>().has(e); }
    template <class A, class... Rest, class F> void each(F&& f) {
        auto& pa = pool<A>();
        for (size_t i = 0; i < pa.data.size(); ++i) {
            Entity e = pa.ents[i];
            if ((pool<Rest>().has(e) && ...)) f(e, pa.data[i], pool<Rest>().get(e)...);
        }
    }
};
}
