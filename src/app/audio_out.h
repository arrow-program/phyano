// WASAPI shared-mode, event driven float output.
#pragma once
#include <atomic>
#include <functional>
#include <string>
#include <thread>

class AudioOut {
public:
    using Callback = std::function<void(float* interleaved, int frames)>;
    ~AudioOut() { stop(); }
    bool start(int sampleRate, Callback cb, std::string& err);
    void stop();
    std::string deviceName() const { return device_; }
    double latencyMs() const { return latencyMs_; }

private:
    void run(int fs);
    Callback cb_;
    std::thread th_;
    std::atomic<bool> run_{false};
    std::atomic<int> state_{0};  // 0 starting, 1 ok, -1 failed
    std::string err_, device_;
    double latencyMs_ = 0;
};
