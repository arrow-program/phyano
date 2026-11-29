// Small fork/join thread pool for per-block parallel work (strings, modes, convolution).
#pragma once
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>
#include <immintrin.h>

namespace phy {

class ThreadPool {
public:
    explicit ThreadPool(int threads = 0) {
        int n = threads > 0 ? threads : (int)std::thread::hardware_concurrency() - 1;
        if (n < 0) n = 0;
        for (int i = 0; i < n; ++i) workers_.emplace_back([this] { run(); });
    }
    ~ThreadPool() {
        {
            std::lock_guard<std::mutex> lk(m_);
            quit_ = true;
            ++gen_;
        }
        cv_.notify_all();
        for (auto& t : workers_) t.join();
    }
    int size() const { return (int)workers_.size() + 1; }

    // Runs fn(i) for i in [0,count). The caller participates. Blocks until finished.
    void parallelFor(int count, const std::function<void(int)>& fn) {
        if (count <= 0) return;
        if (workers_.empty() || count == 1) {
            for (int i = 0; i < count; ++i) fn(i);
            return;
        }
        {
            std::lock_guard<std::mutex> lk(m_);
            fn_ = &fn;
            count_ = count;
            next_.store(0);
            done_.store(0);
            ++gen_;
        }
        cv_.notify_all();
        work();
        while (done_.load(std::memory_order_acquire) < count) _mm_pause();
        // wait until no worker still references fn_
        while (busy_.load(std::memory_order_acquire) > 0) _mm_pause();
    }

private:
    void work() {
        for (;;) {
            int i = next_.fetch_add(1);
            if (i >= count_) break;
            (*fn_)(i);
            done_.fetch_add(1, std::memory_order_release);
        }
    }
    void run() {
        uint64_t seen = 0;
        for (;;) {
            // short spin before sleeping keeps wake-up latency low for audio blocks
            bool got = false;
            for (int spin = 0; spin < 4000; ++spin) {
                if (gen_.load(std::memory_order_acquire) != seen) { got = true; break; }
                _mm_pause();
            }
            std::unique_lock<std::mutex> lk(m_);
            if (!got) cv_.wait(lk, [&] { return gen_.load() != seen; });
            seen = gen_.load();
            if (quit_) return;
            busy_.fetch_add(1);
            lk.unlock();
            work();
            busy_.fetch_sub(1, std::memory_order_release);
        }
    }

    std::vector<std::thread> workers_;
    std::mutex m_;
    std::condition_variable cv_;
    std::atomic<uint64_t> gen_{0};
    std::atomic<int> next_{0}, done_{0}, busy_{0};
    int count_ = 0;
    const std::function<void(int)>* fn_ = nullptr;
    bool quit_ = false;
};

}  // namespace phy
