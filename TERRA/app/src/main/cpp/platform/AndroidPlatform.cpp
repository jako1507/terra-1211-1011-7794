#include "AndroidPlatform.h"
#include <android/looper.h>
#include "../core/Logger.h"
namespace terra {
bool AndroidPlatform::initDisplay(ANativeWindow* win) {
    dpy_ = eglGetDisplay(EGL_DEFAULT_DISPLAY); eglInitialize(dpy_, nullptr, nullptr);
    const EGLint ca[] = {EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_SURFACE_TYPE, EGL_WINDOW_BIT, EGL_RED_SIZE, 8,
                         EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8, EGL_DEPTH_SIZE, 24, EGL_NONE};
    EGLConfig cfg; EGLint n = 0;
    if (!eglChooseConfig(dpy_, ca, &cfg, 1, &n) || n < 1) { LOGE("no EGL config"); return false; }
    surf_ = eglCreateWindowSurface(dpy_, cfg, win, nullptr);
    const EGLint cx[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    ctx_ = eglCreateContext(dpy_, cfg, EGL_NO_CONTEXT, cx);
    if (!eglMakeCurrent(dpy_, surf_, surf_, ctx_)) { LOGE("eglMakeCurrent failed"); return false; }
    EGLint w, h; eglQuerySurface(dpy_, surf_, EGL_WIDTH, &w); eglQuerySurface(dpy_, surf_, EGL_HEIGHT, &h);
    width = w; height = h; eglSwapInterval(dpy_, 1);
    LOGI("EGL ready %dx%d", width, height);
    return true;
}
void AndroidPlatform::termDisplay() {
    if (dpy_ != EGL_NO_DISPLAY) {
        eglMakeCurrent(dpy_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (ctx_ != EGL_NO_CONTEXT) eglDestroyContext(dpy_, ctx_);
        if (surf_ != EGL_NO_SURFACE) eglDestroySurface(dpy_, surf_);
        eglTerminate(dpy_);
    }
    dpy_ = EGL_NO_DISPLAY; ctx_ = EGL_NO_CONTEXT; surf_ = EGL_NO_SURFACE;
}
void AndroidPlatform::swap() { eglSwapBuffers(dpy_, surf_); }
void AndroidPlatform::initSensors() {
    if (queue_) return;
    ASensorManager* mgr = ASensorManager_getInstance();
    queue_ = ASensorManager_createEventQueue(mgr, ALooper_forThread(), 1, nullptr, nullptr);
    for (int type : {ASENSOR_TYPE_ACCELEROMETER, ASENSOR_TYPE_GYROSCOPE})
        if (const ASensor* s = ASensorManager_getDefaultSensor(mgr, type)) {
            ASensorEventQueue_enableSensor(queue_, s); ASensorEventQueue_setEventRate(queue_, s, 16000);
        }
}
void AndroidPlatform::pollSensors() {
    if (!queue_) return;
    ASensorEvent ev;
    while (ASensorEventQueue_getEvents(queue_, &ev, 1) > 0) {
        if (ev.type == ASENSOR_TYPE_ACCELEROMETER) accel = Vec3(ev.acceleration.x, ev.acceleration.y, ev.acceleration.z);
        else if (ev.type == ASENSOR_TYPE_GYROSCOPE) gyro = Vec3(ev.vector.x, ev.vector.y, ev.vector.z);
    }
}
int32_t AndroidPlatform::handleInput(AInputEvent* ev) {
    if (AInputEvent_getType(ev) != AINPUT_EVENT_TYPE_MOTION) return 0;
    int32_t act = AMotionEvent_getAction(ev), a = act & AMOTION_EVENT_ACTION_MASK;
    int idx = (act & AMOTION_EVENT_ACTION_POINTER_INDEX_MASK) >> AMOTION_EVENT_ACTION_POINTER_INDEX_SHIFT;
    size_t cnt = AMotionEvent_getPointerCount(ev);
    if (a == AMOTION_EVENT_ACTION_DOWN || a == AMOTION_EVENT_ACTION_POINTER_DOWN)
        taps.push_back({AMotionEvent_getPointerId(ev, idx), AMotionEvent_getX(ev, idx), AMotionEvent_getY(ev, idx)});
    touches.clear();
    if (a != AMOTION_EVENT_ACTION_UP && a != AMOTION_EVENT_ACTION_CANCEL)
        for (size_t i = 0; i < cnt; ++i)
            if (!(a == AMOTION_EVENT_ACTION_POINTER_UP && (int)i == idx))
                touches.push_back({AMotionEvent_getPointerId(ev, i), AMotionEvent_getX(ev, i), AMotionEvent_getY(ev, i)});
    return 1;
}
float AndroidPlatform::beginFrame() {
    auto now = std::chrono::steady_clock::now();
    if (!started_) { last_ = now; started_ = true; }
    float dt = std::chrono::duration<float>(now - last_).count(); last_ = now;
    fpsAcc_ += dt; ++frames_;
    if (fpsAcc_ >= 1.f) { fps = frames_ / fpsAcc_; LOGI("FPS: %.1f", fps); fpsAcc_ = 0; frames_ = 0; }
    return dt;
}
}
