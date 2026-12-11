#include "JobSystem.h"
#include <algorithm>
namespace terra {
JobSystem::JobSystem(unsigned n) {
    if (n == 0) n = std::max(2u, std::thread::hardware_concurrency());
    for (unsigned i = 0; i < n; ++i) workers_.emplace_back([this] { workerLoop(); });
}
JobSystem::~JobSystem() {
    { std::lock_guard<std::mutex> l(mutex_); stop_ = true; }
    cv_.notify_all();
    for (auto& t : workers_) t.join();
}
void JobSystem::submit(std::function<void()> job) {
    pending_.fetch_add(1);
    { std::lock_guard<std::mutex> l(mutex_); queue_.push_back(std::move(job)); }
    cv_.notify_one();
}
void JobSystem::workerLoop() {
    for (;;) {
        std::function<void()> job;
        {
            std::unique_lock<std::mutex> l(mutex_);
            cv_.wait(l, [this] { return stop_ || !queue_.empty(); });
            if (stop_ && queue_.empty()) return;
            job = std::move(queue_.front()); queue_.pop_front();
        }
        job();
        if (pending_.fetch_sub(1) == 1) { std::lock_guard<std::mutex> l(mutex_); doneCv_.notify_all(); }
    }
}
void JobSystem::wait() {
    std::unique_lock<std::mutex> l(mutex_);
    doneCv_.wait(l, [this] { return pending_.load() == 0; });
}
void JobSystem::parallelFor(size_t count, size_t grain, const std::function<void(size_t, size_t)>& fn) {
    if (count == 0) return;
    grain = std::max<size_t>(1, grain);
    for (size_t b = 0; b < count; b += grain) {
        size_t e = std::min(count, b + grain);
        submit([&fn, b, e] { fn(b, e); });
    }
    wait();
}
}
