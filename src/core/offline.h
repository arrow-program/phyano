// Offline (faster than real time) rendering of a song to a WAV file, on CPU threads or GPU.
#pragma once
#include <atomic>
#include <functional>
#include <memory>
#include <string>

#include "midi_file.h"
#include "params.h"

namespace phy {

struct RenderJob {
    std::shared_ptr<Song> song;
    Params params;
    int sampleRate = 48000;
    bool useGpu = false;
    int threads = 0;
    double tailSec = 4.0;
    bool normalize = true;
    int bits = 24;                 // 16, 24 or 32 (float)
    bool realtimePath = false;     // test: use the live-playback path (block 256, renderRealtime)
    std::wstring zonesPath;        // debug: write the 4 zone signals + 4 bridge segments (8 ch, 32-bit)
    std::wstring outPath;
};

struct RenderStatus {
    std::atomic<float> progress{0};
    std::atomic<bool> cancel{false};
    std::atomic<bool> done{false};
    std::atomic<bool> ok{false};
    std::atomic<double> speedX{0};   // x real time
    std::string message;
    std::string backend;
};

bool renderSong(const RenderJob& job, RenderStatus& st);
bool writeWav(const std::wstring& path, const float* interleaved, size_t frames, int fs, int bits, bool normalize);

}  // namespace phy
