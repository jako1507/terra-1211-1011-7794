#include <android_native_app_glue.h>
#include <algorithm>
#include "core/JobSystem.h"
#include "core/Logger.h"
#include "core/Memory.h"
#include "ecs/ECS.h"
#include "physics/PhysicsWorld.h"
#include "platform/AndroidPlatform.h"
#include "renderer/Renderer.h"
using namespace terra;

struct App {
    AndroidPlatform plat; Renderer ren; JobSystem jobs; ecs::World world; PhysicsWorld phys;
    LinearAllocator frameMem{1 << 20};
    bool ready = false, spawned = false; float yaw = 0.7f, acc = 0.f;
};
static uint32_t gSeed = 12345;
static float rnd() { gSeed = gSeed * 1664525u + 1013904223u; return (gSeed >> 8) / 16777216.f; }

static void spawnScene(App& a) {
    auto& w = a.world;
    ecs::Entity f = w.create();
    w.add(f, ecs::Transform{Vec3(0, -0.5f, 0), Quat(), Vec3(30, 1, 30)});
    Collider fc; fc.shape = Shape::Box; fc.half = Vec3(15, .5f, 15); w.add(f, fc);
    RigidBody fr; fr.makeStatic(); fr.restitution = 0.3f; fr.friction = 0.7f; w.add(f, fr);
    ecs::Renderable frd; frd.mesh = 1; frd.albedo = Vec3(.35f, .37f, .42f); frd.roughness = .85f; w.add(f, frd);
    for (int i = 0; i < 60; ++i) {
        ecs::Entity e = w.create(); bool sphere = (i % 3) != 0; float s = 0.4f + rnd() * 0.5f;
        w.add(e, ecs::Transform{Vec3((rnd() - .5f) * 8, 3.f + i * 0.9f, (rnd() - .5f) * 8), Quat(), sphere ? Vec3(s, s, s) : Vec3(s * 2, s * 2, s * 2)});
        Collider c; if (sphere) c.sphere.radius = s; else { c.shape = Shape::Box; c.half = Vec3(s, s, s); } w.add(e, c);
        RigidBody rb; rb.setMass(s * s * s * 4.f); rb.restitution = 0.45f; w.add(e, rb);
        ecs::Renderable r; r.mesh = sphere ? 0 : 1; r.albedo = Vec3(.3f + rnd() * .7f, .3f + rnd() * .7f, .3f + rnd() * .7f);
        r.metallic = rnd() < .4f ? 1.f : 0.f; r.roughness = .2f + rnd() * .5f; w.add(e, r);
    }
}
static void frame(App& a) {
    auto& p = a.plat;
    float dt = std::min(p.beginFrame(), 0.05f);
    p.pollSensors(); a.frameMem.reset();
    a.yaw += dt * 0.12f + p.gyro.y * dt * 0.6f;
    const float step = 1.f / 120.f; a.acc += dt;
    while (a.acc >= step) { a.phys.step(a.world, a.jobs, step); a.acc -= step; }
    // camera
    Vec3 eye(std::sin(a.yaw) * 17.f, 9.f, std::cos(a.yaw) * 17.f), target(0, 1.5f, 0);
    const float fov = 1.0472f, asp = (float)p.width / p.height, th = std::tan(fov * .5f);
    Mat4 view = Mat4::lookAt(eye, target, Vec3(0, 1, 0)), proj = Mat4::perspective(fov, asp, 0.1f, 100.f);
    Vec3 fwd = normalize(target - eye), right = normalize(cross(fwd, Vec3(0, 1, 0))), up = cross(right, fwd);
    // touch -> raycast -> push object
    for (const Touch& t : p.taps) {
        float nx = 2.f * t.x / p.width - 1.f, ny = 1.f - 2.f * t.y / p.height;
        Ray ray{eye, normalize(fwd + right * (nx * asp * th) + up * (ny * th))};
        RaycastHit h = a.phys.raycast(a.world, ray);
        if (h.hit && a.world.has<RigidBody>(h.entity)) {
            RigidBody& rb = a.world.get<RigidBody>(h.entity);
            if (!rb.isStatic) rb.velocity = rb.velocity + (ray.dir * 14.f + Vec3(0, 5.f, 0));
        }
    }
    p.taps.clear();
    std::vector<RenderItem> items;
    a.world.each<ecs::Transform, ecs::Renderable>([&](ecs::Entity, ecs::Transform& t, ecs::Renderable& r) {
        items.push_back({r.mesh, Mat4::trs(t.pos, t.rot, t.scale), r.albedo, r.metallic, r.roughness});
    });
    a.ren.render(items, view, proj, eye, Vec3(-0.45f, -1.f, -0.3f));
    p.swap();
}
static void onCmd(android_app* app, int32_t cmd) {
    App& a = *static_cast<App*>(app->userData);
    switch (cmd) {
    case APP_CMD_INIT_WINDOW:
        if (app->window && a.plat.initDisplay(app->window)) {
            a.ren.init(a.plat.width, a.plat.height); a.plat.initSensors();
            if (!a.spawned) { spawnScene(a); a.spawned = true; }
            a.ready = true;
        }
        break;
    case APP_CMD_TERM_WINDOW: a.ready = false; a.ren.shutdown(); a.plat.termDisplay(); break;
    default: break;
    }
}
static int32_t onInput(android_app* app, AInputEvent* ev) { return static_cast<App*>(app->userData)->plat.handleInput(ev); }

extern "C" void android_main(android_app* app) {
    static App a; // survives for process lifetime
    app->userData = &a; app->onAppCmd = onCmd; app->onInputEvent = onInput;
    LOGI("TERRA Engine started, %u worker threads", a.jobs.threadCount());
    for (;;) {
        int ev; void* src = nullptr;
        while (ALooper_pollOnce(a.ready ? 0 : -1, nullptr, &ev, &src) >= 0) {
            if (src) static_cast<android_poll_source*>(src)->process(app, static_cast<android_poll_source*>(src));
            src = nullptr;
            if (app->destroyRequested) { a.ren.shutdown(); a.plat.termDisplay(); return; }
        }
        if (app->destroyRequested) return;
        if (a.ready) frame(a);
    }
}
