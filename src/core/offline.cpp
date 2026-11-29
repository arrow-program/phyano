#include "offline.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "engine.h"
#include "gpu_strings.h"
#include "room.h"
#include "i18n.h"

namespace phy {

bool writeWav(const std::wstring& path, const float* x, size_t frames, int fs, int bits, bool normalize) {
    FILE* f = _wfopen(path.c_str(), L"wb");
    if (!f) return false;
    float peak = 0;
    for (size_t i = 0; i < frames * 2; ++i) peak = std::max(peak, std::fabs(x[i]));
    float g = 1.0f;
    if (normalize && peak > 1e-9f) g = 0.891f / peak;  // -1 dBFS
    const int ch = 2;
    const bool isFloat = bits == 32;
    const int bps = bits / 8;
    uint32_t dataBytes = (uint32_t)(frames * ch * bps);
    auto w32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto w16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f);
    w32(36 + dataBytes);
    fwrite("WAVEfmt ", 1, 8, f);
    w32(16);
    w16(isFloat ? 3 : 1);
    w16(ch);
    w32(fs);
    w32(fs * ch * bps);
    w16((uint16_t)(ch * bps));
    w16((uint16_t)bits);
    fwrite("data", 1, 4, f);
    w32(dataBytes);
    std::vector<unsigned char> buf;
    buf.reserve(65536);
    for (size_t i = 0; i < frames * ch; ++i) {
        float v = x[i] * g;
        if (isFloat) {
            unsigned char* p = (unsigned char*)&v;
            buf.insert(buf.end(), p, p + 4);
        } else {
            v = std::clamp(v, -1.0f, 1.0f);
            if (bits == 16) {
                int16_t s = (int16_t)std::lround(v * 32767.0f);
                unsigned char* p = (unsigned char*)&s;
                buf.insert(buf.end(), p, p + 2);
            } else {
                int32_t s = (int32_t)std::lround(v * 8388607.0f);
                buf.push_back((unsigned char)(s & 0xFF));
                buf.push_back((unsigned char)((s >> 8) & 0xFF));
                buf.push_back((unsigned char)((s >> 16) & 0xFF));
            }
        }
        if (buf.size() > 60000) {
            fwrite(buf.data(), 1, buf.size(), f);
            buf.clear();
        }
    }
    fwrite(buf.data(), 1, buf.size(), f);
    fclose(f);
    return true;
}

// raw 32-bit float multichannel WAV (debug dumps)
static void writeWavMulti(const std::wstring& path, const float* x, size_t frames, int ch, int fs) {
    FILE* f = _wfopen(path.c_str(), L"wb");
    if (!f) return;
    uint32_t dataBytes = (uint32_t)(frames * ch * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVEfmt ", 1, 8, f);
    u32(16); u16(3); u16((uint16_t)ch); u32(fs); u32(fs * ch * 4); u16((uint16_t)(ch * 4)); u16(32);
    fwrite("data", 1, 4, f); u32(dataBytes);
    fwrite(x, 4, frames * ch, f);
    fclose(f);
}

bool renderSong(const RenderJob& job, RenderStatus& st) {
    auto t0 = std::chrono::steady_clock::now();
    st.done = false;
    st.ok = false;
    if (!job.song) { st.message = tr("曲がありません"); st.done = true; return false; }
    const int fs = job.sampleRate;
    std::unique_ptr<GpuStrings> gpu;
    if (job.useGpu) {
        gpu = std::make_unique<GpuStrings>();
        std::string err;
        if (!gpu->init(fs, err)) {
            st.message = tr("GPU初期化失敗: ") + err;
            st.done = true;
            return false;
        }
        st.backend = gpu->adapterName();
    } else {
        st.backend = "CPU";
    }
    const int B = job.realtimePath ? 256 : (job.useGpu ? 1024 : 512);
    Engine eng(fs, B, job.threads, job.realtimePath);
    if (gpu) eng.setBackend(gpu.get());
    eng.setParams(job.params);
    st.message = tr("部屋のインパルス応答を計算中...");
    auto ir = computeRoomIR(job.params, fs, &st.cancel);
    if (!ir) { st.message = tr("キャンセルされました"); st.done = true; return false; }
    eng.setKernel(MatrixConvolver::makeKernel(*ir, eng.blockSize()));
    eng.setSong(job.song);
    eng.play();
    const double total = job.song->length / std::max(0.05f, job.params.out.tempo) + job.tailSec + ir->len / (double)fs * 0.5;
    const size_t totalFrames = (size_t)(total * fs);
    std::vector<float> outBuf;
    outBuf.reserve(totalFrames * 2 + B * 2);
    std::vector<float> l(B), r(B);
    std::vector<float> zoneBuf;
    st.message = tr("レンダリング中...");
    auto tRender = std::chrono::steady_clock::now();
    size_t done = 0;
    while (done < totalFrames) {
        if (st.cancel) { st.message = tr("キャンセルされました"); st.done = true; return false; }
        if (!job.zonesPath.empty() && !job.realtimePath) {
            eng.processBlock(l.data(), r.data());
            const float* z = eng.debugZones();
            const float* sg = eng.debugSegs();
            for (int t = 0; t < B; ++t) {
                for (int k = 0; k < kNumZones; ++k) zoneBuf.push_back(z[(size_t)k * B + t]);
                for (int k = 0; k < 4; ++k) zoneBuf.push_back(sg[(size_t)(k + 3) * B + t]);
            }
            for (int t = 0; t < B; ++t) { outBuf.push_back(l[t]); outBuf.push_back(r[t]); }
        } else if (job.realtimePath) {
            std::vector<float> il(B * 2);
            eng.renderRealtime(il.data(), B);
            outBuf.insert(outBuf.end(), il.begin(), il.end());
        } else {
            eng.processBlock(l.data(), r.data());
            for (int t = 0; t < B; ++t) {
                outBuf.push_back(l[t]);
                outBuf.push_back(r[t]);
            }
        }
        done += B;
        st.progress = (float)done / totalFrames;
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - tRender).count();
        if (el > 0) st.speedX = (done / (double)fs) / el;
    }
    st.message = tr("WAVを書き出し中...");
    if (!job.zonesPath.empty()) writeWavMulti(job.zonesPath, zoneBuf.data(), zoneBuf.size() / 8, 8, fs);
    float rawPeak = 0;
    for (float v : outBuf) rawPeak = std::max(rawPeak, std::fabs(v));
    bool ok = writeWav(job.outPath, outBuf.data(), outBuf.size() / 2, fs, job.bits, job.normalize);
    double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    char msg[256];
    snprintf(msg, sizeof(msg), tr("%s: %.1f 秒の音声を %.1f 秒で生成 (%.2f倍速, %s) ピーク %.1f dBFS"), ok ? tr("完了") : tr("書き込み失敗"),
             outBuf.size() / 2.0 / fs, el, outBuf.size() / 2.0 / fs / el, st.backend.c_str(),
             20 * std::log10(std::max(rawPeak, 1e-9f)));
    st.message = msg;
    st.ok = ok;
    st.progress = 1;
    st.done = true;
    return ok;
}

}  // namespace phy
