#include "video_export.h"

#include <windows.h>
#include <d3d11.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <codecapi.h>
#include <wrl/client.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../core/engine.h"
#include "../core/i18n.h"
#include "../core/room.h"

using Microsoft::WRL::ComPtr;
using phy::tr;

namespace {

constexpr int kFs = 48000;     // AAC accepts 44.1 / 48 kHz; the live engine runs at 48 kHz too
constexpr int kBlock = 512;

std::string hrText(const char* what, HRESULT hr) {
    char b[160];
    snprintf(b, sizeof(b), "%s (HRESULT 0x%08lX)", what, (unsigned long)hr);
    return b;
}

// H.264 + AAC MP4 writer (Media Foundation sink writer)
struct Mp4Writer {
    ComPtr<IMFSinkWriter> w;
    DWORD vs = 0, as = 0;
    int W = 0, H = 0, fps = 30;
    bool open(const std::wstring& path, int width, int height, int rate, bool hw, std::string& err) {
        W = width;
        H = height;
        fps = rate;
        ComPtr<IMFAttributes> attr;
        MFCreateAttributes(&attr, 3);
        attr->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, hw ? TRUE : FALSE);
        attr->SetGUID(MF_TRANSCODE_CONTAINERTYPE, MFTranscodeContainerType_MPEG4);
        HRESULT hr = MFCreateSinkWriterFromURL(path.c_str(), nullptr, attr.Get(), &w);
        if (FAILED(hr)) { err = hrText(tr("出力ファイルを作成できません"), hr); return false; }
        // ---- video
        const UINT32 bitrate = (UINT32)std::clamp((double)W * H * fps * 0.2, 2e6, 80e6);
        ComPtr<IMFMediaType> vo, vi;
        MFCreateMediaType(&vo);
        vo->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
        vo->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264);
        vo->SetUINT32(MF_MT_AVG_BITRATE, bitrate);
        vo->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
        vo->SetUINT32(MF_MT_MPEG2_PROFILE, eAVEncH264VProfile_High);
        MFSetAttributeSize(vo.Get(), MF_MT_FRAME_SIZE, W, H);
        MFSetAttributeRatio(vo.Get(), MF_MT_FRAME_RATE, fps, 1);
        MFSetAttributeRatio(vo.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
        vo->SetUINT32(MF_MT_YUV_MATRIX, MFVideoTransferMatrix_BT709);
        vo->SetUINT32(MF_MT_VIDEO_PRIMARIES, MFVideoPrimaries_BT709);
        vo->SetUINT32(MF_MT_VIDEO_NOMINAL_RANGE, MFNominalRange_16_235);
        hr = w->AddStream(vo.Get(), &vs);
        if (FAILED(hr)) { err = hrText(tr("H.264 エンコーダを使えません"), hr); return false; }
        MFCreateMediaType(&vi);
        vi->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
        vi->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12);
        vi->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
        vi->SetUINT32(MF_MT_DEFAULT_STRIDE, (UINT32)W);
        MFSetAttributeSize(vi.Get(), MF_MT_FRAME_SIZE, W, H);
        MFSetAttributeRatio(vi.Get(), MF_MT_FRAME_RATE, fps, 1);
        MFSetAttributeRatio(vi.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
        vi->SetUINT32(MF_MT_YUV_MATRIX, MFVideoTransferMatrix_BT709);
        vi->SetUINT32(MF_MT_VIDEO_PRIMARIES, MFVideoPrimaries_BT709);
        vi->SetUINT32(MF_MT_VIDEO_NOMINAL_RANGE, MFNominalRange_16_235);
        hr = w->SetInputMediaType(vs, vi.Get(), nullptr);
        if (FAILED(hr)) { err = hrText(tr("H.264 エンコーダを使えません"), hr); return false; }
        // ---- audio
        ComPtr<IMFMediaType> ao, ai;
        MFCreateMediaType(&ao);
        ao->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Audio);
        ao->SetGUID(MF_MT_SUBTYPE, MFAudioFormat_AAC);
        ao->SetUINT32(MF_MT_AUDIO_BITS_PER_SAMPLE, 16);
        ao->SetUINT32(MF_MT_AUDIO_SAMPLES_PER_SECOND, kFs);
        ao->SetUINT32(MF_MT_AUDIO_NUM_CHANNELS, 2);
        ao->SetUINT32(MF_MT_AUDIO_AVG_BYTES_PER_SECOND, 24000);  // 192 kbit/s
        hr = w->AddStream(ao.Get(), &as);
        if (FAILED(hr)) { err = hrText(tr("AAC エンコーダを使えません"), hr); return false; }
        MFCreateMediaType(&ai);
        ai->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Audio);
        ai->SetGUID(MF_MT_SUBTYPE, MFAudioFormat_PCM);
        ai->SetUINT32(MF_MT_AUDIO_BITS_PER_SAMPLE, 16);
        ai->SetUINT32(MF_MT_AUDIO_SAMPLES_PER_SECOND, kFs);
        ai->SetUINT32(MF_MT_AUDIO_NUM_CHANNELS, 2);
        ai->SetUINT32(MF_MT_AUDIO_BLOCK_ALIGNMENT, 4);
        ai->SetUINT32(MF_MT_AUDIO_AVG_BYTES_PER_SECOND, kFs * 4);
        hr = w->SetInputMediaType(as, ai.Get(), nullptr);
        if (FAILED(hr)) { err = hrText(tr("AAC エンコーダを使えません"), hr); return false; }
        hr = w->BeginWriting();
        if (FAILED(hr)) { err = hrText(tr("エンコーダを開始できません"), hr); return false; }
        return true;
    }
    bool write(DWORD stream, const void* data, size_t bytes, LONGLONG t, LONGLONG dur) {
        ComPtr<IMFMediaBuffer> buf;
        if (FAILED(MFCreateMemoryBuffer((DWORD)bytes, &buf))) return false;
        BYTE* p = nullptr;
        if (FAILED(buf->Lock(&p, nullptr, nullptr))) return false;
        std::memcpy(p, data, bytes);
        buf->Unlock();
        buf->SetCurrentLength((DWORD)bytes);
        ComPtr<IMFSample> s;
        if (FAILED(MFCreateSample(&s))) return false;
        s->AddBuffer(buf.Get());
        s->SetSampleTime(t);
        s->SetSampleDuration(dur);
        return SUCCEEDED(w->WriteSample(stream, s.Get()));
    }
    // frame n of NV12 data
    bool video(const std::vector<uint8_t>& nv12, int64_t n) {
        LONGLONG t0 = (LONGLONG)(n * 10000000LL / fps), t1 = (LONGLONG)((n + 1) * 10000000LL / fps);
        return write(vs, nv12.data(), nv12.size(), t0, t1 - t0);
    }
    // interleaved stereo 16-bit, starting at sample index s0 of the recording
    bool audio(const std::vector<int16_t>& pcm, int64_t s0) {
        const int64_t frames = (int64_t)pcm.size() / 2;
        LONGLONG t0 = (LONGLONG)(s0 * 10000000LL / kFs), t1 = (LONGLONG)((s0 + frames) * 10000000LL / kFs);
        return write(as, pcm.data(), pcm.size() * sizeof(int16_t), t0, t1 - t0);
    }
};

// RGBA (rw x rh, rows of `pitch` bytes) -> NV12 (W x H), BT.709 limited range; ss = 1 or 2 (box filter)
void toNV12(const uint8_t* src, int pitch, int ss, int W, int H, std::vector<float>& rgb, std::vector<uint8_t>& out) {
    rgb.resize((size_t)W * H * 3);
    const float k = 1.0f / (ss * ss);
    for (int y = 0; y < H; ++y) {
        float* d = &rgb[(size_t)y * W * 3];
        for (int x = 0; x < W; ++x) {
            float r = 0, g = 0, b = 0;
            for (int j = 0; j < ss; ++j) {
                const uint8_t* s = src + (size_t)(y * ss + j) * pitch + (size_t)x * ss * 4;
                for (int i = 0; i < ss; ++i) { r += s[i * 4]; g += s[i * 4 + 1]; b += s[i * 4 + 2]; }
            }
            d[x * 3] = r * k;
            d[x * 3 + 1] = g * k;
            d[x * 3 + 2] = b * k;
        }
    }
    out.resize((size_t)W * H * 3 / 2);
    uint8_t* Y = out.data();
    uint8_t* UV = out.data() + (size_t)W * H;
    auto luma = [](const float* p) { return 0.2126f * p[0] + 0.7152f * p[1] + 0.0722f * p[2]; };
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
            Y[(size_t)y * W + x] = (uint8_t)std::clamp(16.0f + luma(&rgb[((size_t)y * W + x) * 3]) * (219.0f / 255.0f) + 0.5f, 0.0f, 255.0f);
    for (int y = 0; y < H / 2; ++y)
        for (int x = 0; x < W / 2; ++x) {
            float r = 0, g = 0, b = 0;
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 2; ++i) {
                    const float* p = &rgb[((size_t)(y * 2 + j) * W + x * 2 + i) * 3];
                    r += p[0]; g += p[1]; b += p[2];
                }
            r *= 0.25f; g *= 0.25f; b *= 0.25f;
            const float l = 0.2126f * r + 0.7152f * g + 0.0722f * b;
            const float cb = 128.0f + (b - l) / 1.8556f * (224.0f / 255.0f);
            const float cr = 128.0f + (r - l) / 1.5748f * (224.0f / 255.0f);
            UV[(size_t)y * W + x * 2] = (uint8_t)std::clamp(cb + 0.5f, 0.0f, 255.0f);
            UV[(size_t)y * W + x * 2 + 1] = (uint8_t)std::clamp(cr + 0.5f, 0.0f, 255.0f);
        }
}

struct ComMf {
    bool com = false, mf = false;
    ComMf() {
        com = SUCCEEDED(CoInitializeEx(nullptr, COINIT_MULTITHREADED));
        mf = SUCCEEDED(MFStartup(MF_VERSION));
    }
    ~ComMf() {
        if (mf) MFShutdown();
        if (com) CoUninitialize();
    }
};

}  // namespace

bool exportVideo(const VideoJob& job, phy::RenderStatus& st) {
    auto t0 = std::chrono::steady_clock::now();
    st.done = false;
    st.ok = false;
    auto fail = [&](const std::string& m) {
        st.message = m;
        st.done = true;
        return false;
    };
    if (!job.song) return fail(tr("曲がありません"));
    const double len = job.song->length;
    const double start = std::clamp(job.startSec, 0.0, len);
    const double end = job.endSec < 0 ? len : std::clamp(job.endSec, start, len);
    if (end - start < 0.05 && job.tailSec < 0.05) return fail(tr("開始と終了の間が短すぎます"));
    const int W = job.width & ~1, H = job.height & ~1;
    const int ss = job.supersample ? 2 : 1;
    const int RW = W * ss, RH = H * ss;
    const int fps = std::clamp(job.fps, 1, 240);

    ComMf cm;
    if (!cm.mf) return fail(tr("Media Foundation を初期化できません"));

    // ---- private Direct3D device and renderer (the UI thread keeps its own)
    ComPtr<ID3D11Device> dev;
    ComPtr<ID3D11DeviceContext> ctx;
    const D3D_FEATURE_LEVEL fl[] = {D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0};
    HRESULT hr = D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, fl, 2, D3D11_SDK_VERSION, &dev, nullptr, &ctx);
    if (FAILED(hr)) return fail(hrText(tr("Direct3D 11 の初期化に失敗しました"), hr));
    auto r3d = std::make_unique<Renderer3D>();
    if (!r3d->init(dev.Get(), ctx.Get())) return fail(tr("シェーダの初期化に失敗しました"));
    r3d->cam = job.cam;
    r3d->resize(RW, RH);
    D3D11_TEXTURE2D_DESC td{};
    td.Width = RW;
    td.Height = RH;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.BindFlags = D3D11_BIND_RENDER_TARGET;
    ComPtr<ID3D11Texture2D> rt, stage;
    ComPtr<ID3D11RenderTargetView> rtv;
    if (FAILED(dev->CreateTexture2D(&td, nullptr, &rt)) || FAILED(dev->CreateRenderTargetView(rt.Get(), nullptr, &rtv)))
        return fail(tr("描画用テクスチャを作れません"));
    td.BindFlags = 0;
    td.Usage = D3D11_USAGE_STAGING;
    td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    if (FAILED(dev->CreateTexture2D(&td, nullptr, &stage))) return fail(tr("描画用テクスチャを作れません"));

    // ---- engine (realtime mode: same master path as live playback and it publishes visual frames)
    phy::Params P = job.params;
    P.out.simSpeed = 1.0f;
    phy::Engine eng(kFs, kBlock, 0, true);
    eng.setParams(P);
    st.backend = "CPU";
    st.message = tr("部屋のインパルス応答を計算中...");
    auto ir = phy::computeRoomIR(P, kFs, &st.cancel);
    if (!ir) return fail(tr("キャンセルされました"));
    eng.setKernel(phy::MatrixConvolver::makeKernel(*ir, eng.blockSize()));
    eng.setSong(job.song);
    const double seekT = std::max(0.0, start - std::max(0.0, job.prerollSec));
    eng.seek(seekT);
    eng.play();

    const double tempo = std::max(0.05f, P.out.tempo);
    const int64_t S0 = (int64_t)std::llround((start - seekT) / tempo * kFs);  // first recorded sample
    const int64_t S1 = S0 + (int64_t)std::llround((end - start) / tempo * kFs);  // keys released here
    const int64_t S2 = S1 + (int64_t)std::llround(std::max(0.0, job.tailSec) * kFs);  // end of the file
    const int64_t nFrames = std::max<int64_t>(1, (int64_t)std::ceil((double)(S2 - S0) * fps / kFs));
    auto frameSample = [&](int64_t n) { return S0 + (int64_t)std::llround((double)n * kFs / fps); };
    const bool cutEarly = end < len - 1e-3;
    const int64_t fadeIn = start > 0 ? kFs / 50 : 0;                                // 20 ms against a click
    const int64_t fadeOut = std::max<int64_t>(kFs / 50, std::min<int64_t>(S2 - S1, 2 * kFs));

    Mp4Writer mp4;
    std::string err;
    if (!mp4.open(job.outPath, W, H, fps, true, err)) {
        mp4.w.Reset();
        if (!mp4.open(job.outPath, W, H, fps, false, err)) return fail(err);
    }

    SceneInput scene = job.scene;
    scene.p = &P;
    scene.highlightKey = -1;
    phy::VisualFrame* vf = new phy::VisualFrame();
    std::unique_ptr<phy::VisualFrame> vfOwn(vf);
    std::vector<float> l(kBlock), r(kBlock), rgb;
    std::vector<int16_t> pcm;
    std::vector<uint8_t> nv12;
    pcm.reserve(kBlock * 2);
    int64_t sim = 0, frame = 0;
    bool released = false;
    st.message = tr("動画をレンダリング中...");
    auto tRender = std::chrono::steady_clock::now();
    auto abort = [&](const std::string& m) {
        mp4.w.Reset();  // not finalised: remove the partial file
        DeleteFileW(job.outPath.c_str());
        return fail(m);
    };
    while (sim < S2 || frame < nFrames) {
        if (st.cancel) return abort(tr("キャンセルされました"));
        if (cutEarly && !released && sim + kBlock / 2 >= S1) {
            eng.pause();  // lift the keys at the end point (the pedals stay as they are and ring into the tail)
            released = true;
        }
        eng.processBlock(l.data(), r.data());
        // audio of this block inside [S0, S2)
        pcm.clear();
        int64_t first = -1;
        for (int t = 0; t < kBlock; ++t) {
            const int64_t s = sim + t;
            if (s < S0 || s >= S2) continue;
            if (first < 0) first = s - S0;
            float g = 1.0f;
            if (s - S0 < fadeIn) g = (float)(s - S0) / fadeIn;
            if (S2 - s < fadeOut) {
                float x = (float)(S2 - s) / fadeOut;
                g *= x * x;
            }
            pcm.push_back((int16_t)std::lround(std::clamp(l[t] * g, -1.0f, 1.0f) * 32767.0f));
            pcm.push_back((int16_t)std::lround(std::clamp(r[t] * g, -1.0f, 1.0f) * 32767.0f));
        }
        if (!pcm.empty() && !mp4.audio(pcm, first)) return abort(tr("音声の書き込みに失敗しました"));
        sim += kBlock;
        // video frames whose time has been simulated
        while (frame < nFrames && frameSample(frame) < sim) {
            if (!eng.getFrame(frameSample(frame), *vf)) std::memset(vf, 0, sizeof(*vf));
            scene.f = vf;
            const float clear[4] = {0.05f, 0.055f, 0.07f, 1.0f};
            ctx->ClearRenderTargetView(rtv.Get(), clear);
            r3d->render(rtv.Get(), 0, 0, RW, RH, scene);
            ctx->CopyResource(stage.Get(), rt.Get());
            D3D11_MAPPED_SUBRESOURCE ms;
            if (FAILED(ctx->Map(stage.Get(), 0, D3D11_MAP_READ, 0, &ms))) return abort(tr("描画結果を読み出せません"));
            toNV12((const uint8_t*)ms.pData, (int)ms.RowPitch, ss, W, H, rgb, nv12);
            ctx->Unmap(stage.Get(), 0);
            if (!mp4.video(nv12, frame)) return abort(tr("映像の書き込みに失敗しました"));
            ++frame;
        }
        st.progress = (float)std::min(1.0, (double)sim / S2);
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - tRender).count();
        if (el > 0) st.speedX = (sim / (double)kFs) / el;
    }
    st.message = tr("MP4を仕上げ中...");
    hr = mp4.w->Finalize();
    mp4.w.Reset();
    if (FAILED(hr)) return fail(hrText(tr("MP4の仕上げに失敗しました"), hr));
    double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    char msg[256];
    snprintf(msg, sizeof(msg), tr("完了: %.1f 秒の動画 (%dx%d, %d fps) を %.1f 秒で生成"), (S2 - S0) / (double)kFs, W, H, fps, el);
    st.message = msg;
    st.ok = true;
    st.progress = 1;
    st.done = true;
    return true;
}
