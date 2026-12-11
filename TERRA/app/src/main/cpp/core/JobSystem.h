#pragma once
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>
namespace terra {
class JobSystem {
public:
    explicit JobSystem(unsigned threads = 0);
    ~JobSystem();
    void submit(std::function<void()> job);
    void wait();
    // fn(begin,end) is called on chunks of `grain` items, in parallel.
    void parallelFor(size_t count, size_t grain, const std::function<void(size_t, size_t)>& fn);
    unsigned threadCount() const { return (unsigned)workers_.size(); }
private:
    void workerLoop();
    std::vector<std::thread> workers_;
    std::deque<std::function<void()>> queue_;
    std::mutex mutex_;
    std::condition_variable cv_, doneCv_;
    std::atomic<size_t> pending_{0};
    bool stop_ = false;
};
}
