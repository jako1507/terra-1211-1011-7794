#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <utility>
namespace terra {
// Lock-free bump allocator: reset() once per frame.
class LinearAllocator {
public:
    explicit LinearAllocator(size_t bytes) : cap_((bytes + 63) & ~size_t(63)),
        buf_(allocAligned(cap_)) {}
    ~LinearAllocator() { std::free(buf_); }
    LinearAllocator(const LinearAllocator&) = delete;
    LinearAllocator& operator=(const LinearAllocator&) = delete;
    void* alloc(size_t n, size_t al = 16) {
        size_t cur = off_.load(std::memory_order_relaxed), start;
        do { start = (cur + al - 1) & ~(al - 1); if (start + n > cap_) return nullptr; }
        while (!off_.compare_exchange_weak(cur, start + n, std::memory_order_relaxed));
        return buf_ + start;
    }
    template <class T, class... A> T* make(A&&... a) {
        void* p = alloc(sizeof(T), alignof(T));
        return p ? new (p) T(std::forward<A>(a)...) : nullptr;
    }
    void reset() { off_.store(0, std::memory_order_relaxed); }
    size_t used() const { return off_.load(); }
private:
    static uint8_t* allocAligned(size_t n) { // std::aligned_alloc needs API 28; posix_memalign works on API 26
        void* p = nullptr;
        return posix_memalign(&p, 64, n) == 0 ? static_cast<uint8_t*>(p) : nullptr;
    }
    size_t cap_; uint8_t* buf_; std::atomic<size_t> off_{0};
};
}
