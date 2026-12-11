#pragma once
#include <EGL/egl.h>
#include <android/input.h>
#include <android/native_window.h>
#include <android/sensor.h>
#include <chrono>
#include <vector>
#include "../math/TerraMath.h"
namespace terra {
struct Touch { int id; float x, y; };
class AndroidPlatform {
public:
    int width = 0, height = 0;
    float fps = 0.f;
    Vec3 accel, gyro;
    std::vector<Touch> touches; // all active pointers (multi-touch)
    std::vector<Touch> taps;    // pointers pressed this frame
    bool initDisplay(ANativeWindow* w);
    void termDisplay();
    void swap();
    void initSensors();
    void pollSensors();
    int32_t handleInput(AInputEvent* ev);
    float beginFrame(); // returns delta time in seconds
private:
    EGLDisplay dpy_ = EGL_NO_DISPLAY; EGLSurface surf_ = EGL_NO_SURFACE; EGLContext ctx_ = EGL_NO_CONTEXT;
    ASensorEventQueue* queue_ = nullptr;
    std::chrono::steady_clock::time_point last_{}; bool started_ = false; float fpsAcc_ = 0; int frames_ = 0;
};
}
