#include "audio_out.h"

#include <windows.h>
#include <audioclient.h>
#include <avrt.h>
#include <initguid.h>
#include <propkeydef.h>
#include <propsys.h>
#include <functiondiscoverykeys_devpkey.h>
#include <mmdeviceapi.h>
#include <mmreg.h>
#include <ksmedia.h>

#include <vector>
#include "../core/i18n.h"
using phy::tr;

bool AudioOut::start(int sampleRate, Callback cb, std::string& err) {
    stop();
    cb_ = std::move(cb);
    run_ = true;
    state_ = 0;
    th_ = std::thread([this, sampleRate] { run(sampleRate); });
    while (state_ == 0) Sleep(1);
    if (state_ < 0) {
        err = err_;
        th_.join();
        return false;
    }
    return true;
}

void AudioOut::stop() {
    run_ = false;
    if (th_.joinable()) th_.join();
}

void AudioOut::run(int fs) {
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    IMMDeviceEnumerator* en = nullptr;
    IMMDevice* dev = nullptr;
    IAudioClient* client = nullptr;
    IAudioRenderClient* render = nullptr;
    HANDLE ev = nullptr;
    HANDLE task = nullptr;
    auto fail = [&](const char* m) {
        err_ = m;
        state_ = -1;
    };
    do {
        if (FAILED(CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL, __uuidof(IMMDeviceEnumerator), (void**)&en))) {
            fail(tr("MMDeviceEnumerator の作成に失敗"));
            break;
        }
        if (FAILED(en->GetDefaultAudioEndpoint(eRender, eConsole, &dev))) { fail(tr("出力デバイスがありません")); break; }
        IPropertyStore* ps = nullptr;
        if (SUCCEEDED(dev->OpenPropertyStore(STGM_READ, &ps))) {
            PROPVARIANT pv;
            PropVariantInit(&pv);
            if (SUCCEEDED(ps->GetValue(PKEY_Device_FriendlyName, &pv)) && pv.vt == VT_LPWSTR) {
                char buf[256];
                WideCharToMultiByte(CP_UTF8, 0, pv.pwszVal, -1, buf, sizeof(buf), nullptr, nullptr);
                device_ = buf;
            }
            PropVariantClear(&pv);
            ps->Release();
        }
        if (FAILED(dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, (void**)&client))) { fail(tr("IAudioClient 失敗")); break; }
        WAVEFORMATEXTENSIBLE wf{};
        wf.Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
        wf.Format.nChannels = 2;
        wf.Format.nSamplesPerSec = fs;
        wf.Format.wBitsPerSample = 32;
        wf.Format.nBlockAlign = 8;
        wf.Format.nAvgBytesPerSec = fs * 8;
        wf.Format.cbSize = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
        wf.Samples.wValidBitsPerSample = 32;
        wf.dwChannelMask = SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT;
        wf.SubFormat = KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
        DWORD flags = AUDCLNT_STREAMFLAGS_EVENTCALLBACK | AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM |
                      AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
        REFERENCE_TIME dur = 400000;  // 40 ms
        if (FAILED(client->Initialize(AUDCLNT_SHAREMODE_SHARED, flags, dur, 0, (WAVEFORMATEX*)&wf, nullptr))) {
            fail(tr("オーディオ初期化に失敗"));
            break;
        }
        ev = CreateEvent(nullptr, FALSE, FALSE, nullptr);
        client->SetEventHandle(ev);
        UINT32 bufFrames = 0;
        client->GetBufferSize(&bufFrames);
        latencyMs_ = bufFrames * 1000.0 / fs;
        if (FAILED(client->GetService(__uuidof(IAudioRenderClient), (void**)&render))) { fail(tr("RenderClient 失敗")); break; }
        BYTE* data = nullptr;
        if (SUCCEEDED(render->GetBuffer(bufFrames, &data))) render->ReleaseBuffer(bufFrames, AUDCLNT_BUFFERFLAGS_SILENT);
        DWORD idx = 0;
        task = AvSetMmThreadCharacteristicsW(L"Pro Audio", &idx);
        client->Start();
        state_ = 1;
        std::vector<float> tmp;
        while (run_) {
            WaitForSingleObject(ev, 200);
            UINT32 pad = 0;
            if (FAILED(client->GetCurrentPadding(&pad))) break;
            UINT32 avail = bufFrames - pad;
            if (avail == 0) continue;
            if (SUCCEEDED(render->GetBuffer(avail, &data))) {
                cb_((float*)data, (int)avail);
                render->ReleaseBuffer(avail, 0);
            }
        }
        client->Stop();
    } while (false);
    if (task) AvRevertMmThreadCharacteristics(task);
    if (render) render->Release();
    if (client) client->Release();
    if (dev) dev->Release();
    if (en) en->Release();
    if (ev) CloseHandle(ev);
    CoUninitialize();
    if (state_ == 0) state_ = -1;
}
