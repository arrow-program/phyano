#include <array>
#include "ui.h"

#include <windows.h>
#include <commdlg.h>
#include <shellapi.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>

#include "imgui.h"
#include "../core/i18n.h"
using phy::tr;

// translate a fixed table of labels for an ImGui combo
template <size_t N>
static std::array<const char*, N> trList(const char* const (&a)[N]) {
    std::array<const char*, N> r{};
    for (size_t i = 0; i < N; ++i) r[i] = tr(a[i]);
    return r;
}

using namespace phy;

static const char* kNoteNames[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
static std::string noteName(int n) {
    int m = n + kFirstMidi;
    char b[16];
    snprintf(b, sizeof(b), "%s%d", kNoteNames[m % 12], m / 12 - 1);
    return b;
}

static std::wstring fileDialog(void* hwnd, bool save, const wchar_t* filter, const wchar_t* defExt) {
    wchar_t buf[MAX_PATH] = L"";
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = (HWND)hwnd;
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = buf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrDefExt = defExt;
    ofn.Flags = OFN_NOCHANGEDIR | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
    BOOL ok = save ? GetSaveFileNameW(&ofn) : GetOpenFileNameW(&ofn);
    return ok ? std::wstring(buf) : std::wstring();
}

static std::string toUtf8(const std::wstring& w) {
    if (w.empty()) return {};
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr, nullptr);
    std::string s(n, 0);
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, s.data(), n, nullptr, nullptr);
    if (!s.empty() && s.back() == 0) s.pop_back();
    return s;
}

static void tip(const char* t) {
    if (t && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) ImGui::SetTooltip("%s", t);
}
static bool sliderF(const char* label, float* v, float mn, float mx, const char* fmt, const char* t = nullptr,
                    ImGuiSliderFlags fl = 0) {
    bool r = ImGui::SliderFloat(label, v, mn, mx, fmt, fl);
    tip(t);
    return r;
}
static bool sliderI(const char* label, int* v, int mn, int mx, const char* t = nullptr) {
    bool r = ImGui::SliderInt(label, v, mn, mx);
    tip(t);
    return r;
}

// ------------------------------------------------------------------ App
void App::loadMidi(const std::wstring& path) {
    std::string err;
    auto s = loadMidiFile(path, err);
    if (!s) {
        status = tr("MIDI読み込み失敗: ") + err;
        return;
    }
    engine->setSong(s);
    char b[256];
    snprintf(b, sizeof(b), tr("読み込み: %s  (%zu ノート, %.1f 秒)"), s->name.c_str(), s->notes.size(), s->length);
    status = b;
    rollStart = 0;
}

void App::loadDemo() {
    auto s = makeDemoSong();
    engine->setSong(s);
    status = tr("デモ曲を読み込みました");
    rollStart = 0;
}

static bool roomChanged(const Params& a, const Params& b) {
    return !(a.room == b.room) || !(a.mics == b.mics) || a.ham.strikePos != b.ham.strikePos || a.ham.pianoType != b.ham.pianoType;
}

void App::requestIR(double now) { irRequestAt = now; }

void App::pollIR(double now) {
    if (roomChanged(params, irParams) && irRequestAt < 0) irRequestAt = now;
    if (irBusy && irRequestAt > 0) irCancel = true;
    if (irRequestAt > 0 && !irBusy && now - irRequestAt > 0.25) {
        if (irThread.joinable()) irThread.join();
        irRequestAt = -1;
        irParams = params;
        irCancel = false;
        irBusy = true;
        Params pc = params;
        Engine* eng = engine;
        irThread = std::thread([this, pc, eng] {
            auto r = computeRoomIR(pc, eng->sampleRate(), &irCancel);
            if (r) {
                auto k = MatrixConvolver::makeKernel(*r, eng->blockSize());
                eng->setKernel(k);
                std::lock_guard<std::mutex> lk(irMtx);
                ir = r;
            }
            irBusy = false;
        });
    }
}

void App::pollVoicing(double now) {
    if (voiceDone) {
        if (voiceThread.joinable()) voiceThread.join();
        voiceDone = false;
        voiceBusy = false;
        if (!voiceCancel) {
            params.voice.gainDb = voiceRes.gainDb;
            params.voice.valid = true;
            params.voice.scaleRev = kScaleRev;
            voiceFor = voiceRunning;
        }
    }
    const bool stale = !params.voice.valid || !voicingInputsEqual(params, voiceFor);
    const bool want = voiceForce || (params.voice.enabled && params.voice.autoVoice && stale);
    if (!want) { voiceRequestAt = -1; return; }
    if (voiceBusy) {
        if (!voicingInputsEqual(params, voiceRunning)) voiceCancel = true;  // inputs changed again: restart later
        return;
    }
    if (voiceRequestAt < 0) voiceRequestAt = now;
    if (!voiceForce && now - voiceRequestAt < 0.6) return;  // debounce while a slider is being dragged
    voiceRequestAt = -1;
    voiceForce = false;
    voiceRunning = params;
    voiceCancel = false;
    voiceBusy = true;
    voiceProgress = 0;
    voiceThread = std::thread([this] {
        VoicingResult r;
        if (computeVoicing(voiceRunning, r, &voiceCancel, &voiceProgress)) voiceRes = r;
        else voiceCancel = true;
        voiceDone = true;
    });
}

void App::startExport() {
    auto song = engine->song();
    if (!song) { status = tr("曲が読み込まれていません"); return; }
    if (exportPath.empty()) {
        exportPath = fileDialog(hwnd, true, L"WAV (*.wav)\0*.wav\0", L"wav");
        if (exportPath.empty()) return;
    }
    if (renderThread.joinable()) renderThread.join();
    renderSt = std::make_unique<RenderStatus>();
    RenderJob job;
    job.song = song;
    job.params = params;
    job.params.out.simSpeed = 1.0f;
    job.sampleRate = exportRate;
    job.bits = exportBits;
    job.useGpu = exportGpu;
    job.normalize = exportNormalize;
    job.tailSec = exportTail;
    job.outPath = exportPath;
    RenderStatus* st = renderSt.get();
    renderThread = std::thread([job, st] { renderSong(job, *st); });
}

static const int kVideoRes[][2] = {{1280, 720}, {1920, 1080}, {2560, 1440}, {3840, 2160}};

void App::startVideoExport() {
    auto song = engine->song();
    if (!song) { status = tr("曲が読み込まれていません"); return; }
    if (videoPath.empty()) {
        videoPath = fileDialog(hwnd, true, L"MP4 (*.mp4)\0*.mp4\0", L"mp4");
        if (videoPath.empty()) return;
    }
    if (videoThread.joinable()) videoThread.join();
    videoSt = std::make_unique<RenderStatus>();
    VideoJob job;
    job.song = song;
    job.params = params;
    job.cam = renderer->cam;
    job.scene = scene;
    job.startSec = videoStart;
    job.endSec = videoEnd;
    job.prerollSec = videoPreroll;
    job.tailSec = videoTail;
    int ri = std::clamp(videoRes, 0, 3);
    job.width = kVideoRes[ri][0];
    job.height = kVideoRes[ri][1];
    job.fps = videoFps;
    job.supersample = videoSupersample;
    job.outPath = videoPath;
    RenderStatus* st = videoSt.get();
    videoThread = std::thread([job, st] { exportVideo(job, *st); });
}

void App::startUpdateCheck(bool manual) {
    if (updState == UpdChecking || updState == UpdDownloading) return;
    if (updThread.joinable()) updThread.join();
    updManual = manual;
    if (manual) showUpdate = true;
    updState = UpdChecking;
    updThread = std::thread([this] {
        ReleaseInfo r;
        std::string err;
        if (!fetchLatestRelease(r, err)) {
            updErr = err;
            updState = UpdError;
            return;
        }
        updInfo = r;
        updState = compareVersions(r.version, appVersion()) > 0 ? UpdAvailable : UpdLatest;
    });
}

void App::startUpdateInstall() {
    if (updState != UpdAvailable) return;
    if (updThread.joinable()) updThread.join();
    updProgress = 0;
    updState = UpdDownloading;
    updThread = std::thread([this] {
        std::error_code ec;
        auto dir = std::filesystem::temp_directory_path() / L"phyano_update";
        std::filesystem::create_directories(dir, ec);
        std::wstring zip = (dir / L"phyano_update.zip").wstring();
        std::string err;
        if (!downloadFile(updInfo.zipUrl, zip, &updProgress, err) || !installUpdate(zip, err)) {
            updErr = err;
            updState = UpdError;
            return;
        }
        PostMessageW((HWND)hwnd, WM_CLOSE, 0, 0);  // the helper script copies the new files once we have exited
    });
}

static void openUrl(const std::string& url) {
    std::wstring w(url.begin(), url.end());
    ShellExecuteW(nullptr, L"open", w.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
}

static void drawUpdateWindow(App& app) {
    const int st = app.updState;
    // automatic check at start-up: only speak up when there is something new (and not skipped)
    if (!app.showUpdate && !app.updManual && st == App::UpdAvailable && app.updInfo.version != app.settings.skipVersion) {
        app.showUpdate = true;
        app.updManual = true;
    }
    if (!app.showUpdate) return;
    ImGui::SetNextWindowSize(ImVec2(520 * ImGui::GetFontSize() / 16.0f, 0), ImGuiCond_Appearing);
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (!ImGui::Begin(tr("アップデート"), &app.showUpdate, ImGuiWindowFlags_NoCollapse)) {
        ImGui::End();
        return;
    }
    ImGui::Text(tr("現在のバージョン: %s"), appVersion());
    if (st == App::UpdChecking) {
        ImGui::TextUnformatted(tr("確認中..."));
    } else if (st == App::UpdLatest) {
        ImGui::Text(tr("最新版です (%s)"), app.updInfo.version.c_str());
    } else if (st == App::UpdError) {
        ImGui::TextWrapped(tr("確認または更新に失敗しました: %s"), app.updErr.c_str());
        if (ImGui::Button(tr("もう一度"))) app.startUpdateCheck(true);
    } else if (st == App::UpdAvailable || st == App::UpdDownloading) {
        ImGui::Text(tr("新しいバージョン %s があります"), app.updInfo.version.c_str());
        if (!app.updInfo.notes.empty()) {
            ImGui::BeginChild("notes", ImVec2(0, 10 * ImGui::GetTextLineHeightWithSpacing()), ImGuiChildFlags_Borders);
            ImGui::TextWrapped("%s", app.updInfo.notes.c_str());
            ImGui::EndChild();
        }
        if (st == App::UpdDownloading) {
            ImGui::ProgressBar(app.updProgress, ImVec2(-1, 0));
            ImGui::TextDisabled("%s", tr("ダウンロード後に自動で再起動します"));
        } else {
            if (ImGui::Button(tr("ダウンロードして再起動"))) app.startUpdateInstall();
            ImGui::SameLine();
            if (ImGui::Button(tr("あとで"))) app.showUpdate = false;
            ImGui::SameLine();
            if (ImGui::Button(tr("このバージョンをスキップ"))) {
                app.settings.skipVersion = app.updInfo.version;
                saveSettings(app.settings);
                app.showUpdate = false;
            }
            if (ImGui::SmallButton(tr("リリースページを開く"))) openUrl(app.updInfo.pageUrl);
        }
    }
    ImGui::End();
}

static void drawAboutWindow(App& app) {
    if (!app.showAbout) return;
    ImGui::SetNextWindowSize(ImVec2(480 * ImGui::GetFontSize() / 16.0f, 0), ImGuiCond_Appearing);
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::Begin(tr("Phyano について"), &app.showAbout, ImGuiWindowFlags_NoCollapse)) {
        ImGui::Text("Phyano %s", appVersion());
        ImGui::TextWrapped("%s", tr("弦・ハンマー・ダンパー・響板・部屋をすべて物理モデルで計算するピアノ"));
        ImGui::Separator();
        ImGui::TextWrapped("%s", tr("ライセンス: GNU General Public License v3.0"));
        ImGui::TextWrapped("Dear ImGui (MIT License)");
        if (ImGui::Button("GitHub")) openUrl("https://github.com/" PHYANO_REPO);
    }
    ImGui::End();
}

void App::shutdown() {
    if (updThread.joinable()) updThread.join();
    voiceCancel = true;
    if (voiceThread.joinable()) voiceThread.join();
    irCancel = true;
    if (irThread.joinable()) irThread.join();
    if (renderSt) renderSt->cancel = true;
    if (renderThread.joinable()) renderThread.join();
    if (videoSt) videoSt->cancel = true;
    if (videoThread.joinable()) videoThread.join();
    midiIn.close();
}

// ------------------------------------------------------------------ PC keyboard
void handlePcKeyboard(App& app) {
    ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput) return;
    if (ImGui::IsKeyPressed(ImGuiKey_F2, false)) app.flyMode = !app.flyMode;
    static const struct { ImGuiKey k; int semi; } kMap[] = {
        {ImGuiKey_Z, 0},  {ImGuiKey_S, 1},  {ImGuiKey_X, 2},  {ImGuiKey_D, 3},  {ImGuiKey_C, 4},  {ImGuiKey_V, 5},
        {ImGuiKey_G, 6},  {ImGuiKey_B, 7},  {ImGuiKey_H, 8},  {ImGuiKey_N, 9},  {ImGuiKey_J, 10}, {ImGuiKey_M, 11},
        {ImGuiKey_Comma, 12}, {ImGuiKey_Q, 12}, {ImGuiKey_2, 13}, {ImGuiKey_W, 14}, {ImGuiKey_3, 15}, {ImGuiKey_E, 16},
        {ImGuiKey_R, 17}, {ImGuiKey_5, 18}, {ImGuiKey_T, 19}, {ImGuiKey_6, 20}, {ImGuiKey_Y, 21}, {ImGuiKey_7, 22},
        {ImGuiKey_U, 23}, {ImGuiKey_I, 24},
    };
    const int base = 39 + 12 * app.octaveShift;
    for (int i = 0; i < (int)(sizeof(kMap) / sizeof(kMap[0])); ++i) {
        int key = std::clamp(base + kMap[i].semi, 0, kNumKeys - 1);
        if (!app.flyMode && ImGui::IsKeyPressed(kMap[i].k, false) && !app.pcKeysDown[i] && !io.KeyCtrl) {
            app.pcKeysDown[i] = true;
            app.engine->liveNote(key, app.liveVel);
        }
        if (ImGui::IsKeyReleased(kMap[i].k) && app.pcKeysDown[i]) {
            app.pcKeysDown[i] = false;
            app.engine->liveNote(key, 0);
        }
    }
    if (!app.flyMode && ImGui::IsKeyPressed(ImGuiKey_LeftShift, false)) app.engine->livePedal(64, 127);
    if (ImGui::IsKeyReleased(ImGuiKey_LeftShift)) app.engine->livePedal(64, 0);
    if (ImGui::IsKeyPressed(ImGuiKey_Space, false)) {
        if (app.engine->isPlaying()) app.engine->pause();
        else app.engine->play();
    }
    if (ImGui::IsKeyPressed(ImGuiKey_PageUp, false)) app.octaveShift = std::min(3, app.octaveShift + 1);
    if (ImGui::IsKeyPressed(ImGuiKey_PageDown, false)) app.octaveShift = std::max(-3, app.octaveShift - 1);
    if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow)) app.engine->seek(std::max(0.0, app.frame.songTime - 5));
    if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) app.engine->seek(app.frame.songTime + 5);
    if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O, false)) {
        std::wstring p = fileDialog(app.hwnd, false, L"MIDI (*.mid;*.midi)\0*.mid;*.midi\0All\0*.*\0", L"mid");
        if (!p.empty()) app.loadMidi(p);
    }
}

// ------------------------------------------------------------------ piano roll
static void drawPianoRoll(App& app) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 sz = ImGui::GetContentRegionAvail();
    if (sz.x < 50 || sz.y < 40) return;
    auto song = app.engine->song();
    int kLo = 0, kHi = kNumKeys - 1;
    if (song && !song->notes.empty()) {
        kLo = kNumKeys; kHi = 0;
        for (auto& n : song->notes) { kLo = std::min(kLo, n.key); kHi = std::max(kHi, n.key); }
        kLo = std::max(0, kLo - 2);
        kHi = std::min(kNumKeys - 1, kHi + 2);
        while (kHi - kLo < 24) { kLo = std::max(0, kLo - 1); kHi = std::min(kNumKeys - 1, kHi + 1); }
    }
    const float kbW = 46, laneH = 16;
    const float rowsH = sz.y - laneH;
    const int rows = kHi - kLo + 1;
    const float rowH = rowsH / rows;
    const float areaX = p0.x + kbW, areaW = sz.x - kbW;
    double now = app.haveFrame ? app.frame.songTime : app.engine->songTime();
    if (app.rollFollow && app.engine->isPlaying()) app.rollStart = now - 0.25 * areaW / app.rollPxPerSec;
    const double t0 = app.rollStart, t1 = t0 + areaW / app.rollPxPerSec;
    auto X = [&](double t) { return (float)(areaX + (t - t0) * app.rollPxPerSec); };
    auto Y = [&](int k) { return p0.y + (kHi - k) * rowH; };
    dl->AddRectFilled(p0, ImVec2(p0.x + sz.x, p0.y + sz.y), IM_COL32(22, 24, 30, 255));
    dl->PushClipRect(ImVec2(areaX, p0.y), ImVec2(p0.x + sz.x, p0.y + sz.y), true);
    for (int k = kLo; k <= kHi; ++k) {
        if (isBlackKey(k)) dl->AddRectFilled(ImVec2(areaX, Y(k)), ImVec2(p0.x + sz.x, Y(k) + rowH), IM_COL32(28, 30, 38, 255));
        if ((k + kFirstMidi) % 12 == 0) dl->AddLine(ImVec2(areaX, Y(k) + rowH), ImVec2(p0.x + sz.x, Y(k) + rowH), IM_COL32(60, 64, 80, 255));
    }
    double gridStep = app.rollPxPerSec > 60 ? 1.0 : (app.rollPxPerSec > 15 ? 5.0 : 15.0);
    for (double t = std::floor(t0 / gridStep) * gridStep; t < t1; t += gridStep) {
        dl->AddLine(ImVec2(X(t), p0.y), ImVec2(X(t), p0.y + rowsH), IM_COL32(45, 48, 60, 255));
        char b[16];
        snprintf(b, sizeof(b), "%d:%02d", (int)t / 60, (int)t % 60);
        dl->AddText(ImVec2(X(t) + 2, p0.y + 1), IM_COL32(110, 115, 135, 255), b);
    }
    if (song) {
        for (auto& n : song->notes) {
            if (n.t1 < t0 || n.t0 > t1) continue;
            float x0 = X(n.t0), x1 = std::max(X(n.t1), x0 + 2), y = Y(n.key);
            bool on = now >= n.t0 && now <= n.t1;
            float v = n.vel / 127.0f;
            ImU32 col = ImGui::ColorConvertFloat4ToU32(ImVec4(0.25f + 0.7f * v, 0.55f - 0.25f * v, 1.0f - 0.6f * v, on ? 1.0f : 0.75f));
            dl->AddRectFilled(ImVec2(x0, y + 1), ImVec2(x1, y + rowH - 1), col, 2.0f);
            if (on) dl->AddRect(ImVec2(x0, y + 1), ImVec2(x1, y + rowH - 1), IM_COL32(255, 255, 255, 220), 2.0f);
        }
        // pedal lane
        float ly = p0.y + rowsH;
        dl->AddRectFilled(ImVec2(areaX, ly), ImVec2(p0.x + sz.x, p0.y + sz.y), IM_COL32(16, 17, 22, 255));
        double ps = -1;
        for (auto& c : song->ctrls) {
            if (c.cc != 64) continue;
            if (c.value >= 64 && ps < 0) ps = c.t;
            if (c.value < 64 && ps >= 0) {
                if (c.t > t0 && ps < t1) dl->AddRectFilled(ImVec2(X(ps), ly + 3), ImVec2(X(c.t), ly + laneH - 3), IM_COL32(90, 200, 120, 200));
                ps = -1;
            }
        }
        if (ps >= 0) dl->AddRectFilled(ImVec2(X(ps), ly + 3), ImVec2(X(song->length), ly + laneH - 3), IM_COL32(90, 200, 120, 200));
    }
    dl->AddLine(ImVec2(X(now), p0.y), ImVec2(X(now), p0.y + sz.y), IM_COL32(255, 210, 80, 255), 2.0f);
    dl->PopClipRect();
    // keyboard
    for (int k = kLo; k <= kHi; ++k) {
        bool blk = isBlackKey(k);
        float down = app.haveFrame ? app.frame.key[k] : 0;
        ImU32 c = blk ? IM_COL32(20, 20, 24, 255) : IM_COL32(225, 225, 220, 255);
        if (down > 0.05f) c = blk ? IM_COL32(200, 120, 40, 255) : IM_COL32(255, 190, 90, 255);
        float w = blk ? kbW * 0.62f : kbW - 2;
        dl->AddRectFilled(ImVec2(p0.x, Y(k)), ImVec2(p0.x + w, Y(k) + rowH - (blk ? 0 : 0.5f)), c);
        if ((k + kFirstMidi) % 12 == 0 && rowH > 6)
            dl->AddText(ImVec2(p0.x + kbW - 22, Y(k) + rowH * 0.5f - 7), IM_COL32(60, 60, 70, 255), noteName(k).c_str());
    }
    // interaction
    ImGui::InvisibleButton("roll", sz);
    ImGuiIO& io = ImGui::GetIO();
    if (ImGui::IsItemHovered()) {
        if (io.MouseWheel != 0) {
            if (io.KeyShift) app.rollStart -= io.MouseWheel * 60.0 / app.rollPxPerSec * 3;
            else {
                double tm = t0 + (io.MousePos.x - areaX) / app.rollPxPerSec;
                app.rollPxPerSec = std::clamp(app.rollPxPerSec * (io.MouseWheel > 0 ? 1.15f : 1 / 1.15f), 4.0f, 1200.0f);
                app.rollStart = tm - (io.MousePos.x - areaX) / app.rollPxPerSec;
            }
        }
    }
    bool onKb = io.MousePos.x < areaX;
    if (ImGui::IsItemActive()) {
        if (onKb) {
            int k = std::clamp(kHi - (int)((io.MousePos.y - p0.y) / rowH), kLo, kHi);
            if (k != app.mouseKey) {
                if (app.mouseKey >= 0) app.engine->liveNote(app.mouseKey, 0);
                app.engine->liveNote(k, app.liveVel);
                app.mouseKey = k;
                app.selectedKey = k;
            }
        } else if (ImGui::IsMouseClicked(0) || ImGui::IsMouseDragging(0)) {
            double t = std::max(0.0, t0 + (io.MousePos.x - areaX) / app.rollPxPerSec);
            if (ImGui::IsMouseClicked(0)) app.engine->seek(t);
            else if (ImGui::IsMouseDragging(0, 2.0f)) app.rollStart -= io.MouseDelta.x / app.rollPxPerSec, app.rollFollow = false;
        }
    }
    if (!ImGui::IsMouseDown(0) && app.mouseKey >= 0) {
        app.engine->liveNote(app.mouseKey, 0);
        app.mouseKey = -1;
    }
}

// ------------------------------------------------------------------ room map
static void drawRoomMap(App& app) {
    Params& P = app.params;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    float w = ImGui::GetContentRegionAvail().x;
    float s = w / P.room.W;
    float h = std::clamp(P.room.D * s, 120.0f, 420.0f);
    s = std::min(s, h / P.room.D);
    ImVec2 o = ImGui::GetCursorScreenPos();
    auto S = [&](float x, float z) { return ImVec2(o.x + x * s, o.y + (P.room.D - z) * s); };
    dl->AddRectFilled(S(0, P.room.D), S(P.room.W, 0), IM_COL32(60, 45, 32, 255));
    dl->AddRect(S(0, P.room.D), S(P.room.W, 0), IM_COL32(200, 200, 210, 255), 0, 0, 2);
    for (float x = 1; x < P.room.W; x += 1) dl->AddLine(S(x, 0), S(x, P.room.D), IM_COL32(80, 62, 45, 255));
    for (float z = 1; z < P.room.D; z += 1) dl->AddLine(S(0, z), S(P.room.W, z), IM_COL32(80, 62, 45, 255));
    Placement pl = placementFrom(P.room);
    auto outline = caseOutline(P.ham);
    std::vector<ImVec2> pts;
    for (auto& q : outline) {
        Vec3 wp = pl.toWorld({q.x, 0, q.z});
        pts.push_back(S(wp.x, wp.z));
    }
    for (size_t i = 0; i < pts.size(); ++i) dl->AddLine(pts[i], pts[(i + 1) % pts.size()], IM_COL32(20, 20, 20, 255), 2.5f);
    {
        Vec3 a = pl.toWorld({-0.62f, 0, -0.16f}), b = pl.toWorld({0.62f, 0, -0.16f});
        dl->AddLine(S(a.x, a.z), S(b.x, b.z), IM_COL32(240, 240, 230, 255), 3.0f);
    }
    for (int z = 0; z < kNumZones; ++z) {
        Vec3 c = pl.toWorld(zoneCenterLocal(z, P.ham));
        dl->AddCircleFilled(S(c.x, c.z), 3.5f, IM_COL32(255, 190, 60, 255));
    }
    const auto effM = effectiveMics(P);
    const bool singleMic = P.room.micMode != MicPair;
    for (int m = 0; m < kNumMics; ++m) {
        if (singleMic && m == 1 && P.room.micMode == MicSingleMono) continue;
        const MicParams& mp = effM[m];
        Vec3 aim = micAimDir(mp, P);
        ImU32 col = m == 0 ? IM_COL32(255, 90, 80, 255) : IM_COL32(90, 130, 255, 255);
        if (P.room.micMode == MicSingleMono) col = IM_COL32(240, 200, 90, 255);
        ImVec2 c = S(mp.x, mp.z);
        if (!(singleMic && m == 1)) dl->AddCircleFilled(c, 6, P.room.micMode == MicSingleStereo ? IM_COL32(220, 220, 225, 255) : col);
        dl->AddLine(c, S(mp.x + aim.x * 0.8f, mp.z + aim.z * 0.8f), col, 2);
        if (!singleMic) dl->AddText(ImVec2(c.x + 7, c.y - 7), col, m == 0 ? "L" : "R");
        else if (m == 0) dl->AddText(ImVec2(c.x + 7, c.y - 7), col, P.room.micMode == MicSingleMono ? "M" : "XY");
    }
    ImGui::InvisibleButton("roommap", ImVec2(w, P.room.D * s));
    static int drag = -1;
    ImGuiIO& io = ImGui::GetIO();
    auto toWorld = [&](ImVec2 p) { return Vec3{(p.x - o.x) / s, 0, P.room.D - (p.y - o.y) / s}; };
    if (ImGui::IsItemClicked(0)) {
        drag = -1;
        for (int m = 0; m < (singleMic ? 1 : kNumMics); ++m) {
            ImVec2 c = S(P.mics[m].x, P.mics[m].z);
            if (std::hypot(c.x - io.MousePos.x, c.y - io.MousePos.y) < 10) drag = 1 + m;
        }
        if (drag < 0) {
            Vec3 l = pl.toLocal(toWorld(io.MousePos));
            if (l.x > -0.9f && l.x < 0.9f && l.z > -0.3f && l.z < 2.6f) drag = 0;
        }
    }
    if (drag >= 0 && ImGui::IsMouseDown(0)) {
        Vec3 d = {io.MouseDelta.x / s, 0, -io.MouseDelta.y / s};
        if (drag == 0) {
            P.room.pianoX = std::clamp(P.room.pianoX + d.x, 0.5f, P.room.W - 0.5f);
            P.room.pianoZ = std::clamp(P.room.pianoZ + d.z, 0.5f, P.room.D - 0.5f);
        } else {
            MicParams& mp = P.mics[drag - 1];
            mp.x = std::clamp(mp.x + d.x, 0.1f, P.room.W - 0.1f);
            mp.z = std::clamp(mp.z + d.z, 0.1f, P.room.D - 0.1f);
        }
    }
    if (!ImGui::IsMouseDown(0)) drag = -1;
    ImGui::TextDisabled(singleMic ? tr("ドラッグでピアノ／マイクを移動。橙点=響板の放射ゾーン")
                                  : tr("ドラッグでピアノ／マイク(L赤・R青)を移動。橙点=響板の放射ゾーン"));
}

static const char* kMicModeNames[] = {"2本 (L・R 別々)", "1本 モノラル", "1本 ステレオマイク (XY)"};

static void micModeUI(Params& P) {
    int mode = P.room.micMode;
    if (ImGui::Combo(tr("マイク構成"), &mode, trList(kMicModeNames).data(), MicModeCount) && mode != P.room.micMode) {
        if (P.room.micMode == MicPair && mode != MicPair) {
            // the single microphone starts in the middle of the pair
            MicParams& a = P.mics[0];
            const MicParams& b = P.mics[1];
            a.x = 0.5f * (a.x + b.x); a.y = 0.5f * (a.y + b.y); a.z = 0.5f * (a.z + b.z);
        }
        if (mode == MicSingleStereo && P.mics[0].pattern == PatOmni) P.mics[0].pattern = PatCardioid;
        P.room.micMode = mode;
    }
    tip(tr("1本 モノラル: 1つのマイクの音を左右両方に。1本 ステレオマイク: 同じ位置に2つのカプセルを左右に開いて置く (XY 方式)"));
    if (P.room.micMode == MicSingleStereo)
        sliderF(tr("XY の開き角 [deg]"), &P.room.xyAngleDeg, 0, 180, "%.0f", tr("左右カプセルの向きの差。90 度が標準。広いほど左右に広がる"));
}

static void micPreset(Params& P, int preset) {
    Placement pl = placementFrom(P.room);
    auto put = [&](int m, Vec3 local, int pat, bool aim = true) {
        Vec3 w = pl.toWorld(local);
        P.mics[m].x = w.x; P.mics[m].y = local.y; P.mics[m].z = w.z;
        P.mics[m].pattern = pat;
        P.mics[m].autoAim = aim;
    };
    switch (preset) {
        case 0: put(0, {3.0f, 1.7f, 0.55f}, PatOmni); put(1, {3.0f, 1.7f, 1.15f}, PatOmni); break;          // AB audience
        case 1: put(0, {2.2f, 1.6f, 0.9f}, PatCardioid); put(1, {2.2f, 1.6f, 1.07f}, PatCardioid); break;   // ORTF-ish
        case 2: put(0, {-0.09f, 1.22f, -0.42f}, PatOmni, false); put(1, {0.09f, 1.22f, -0.42f}, PatOmni, false);
            P.mics[0].yawDeg = P.mics[1].yawDeg = P.room.pianoYawDeg; P.mics[0].pitchDeg = P.mics[1].pitchDeg = -20; break;  // player
        case 3: put(0, {-0.3f, 1.25f, 0.9f}, PatCardioid, false); put(1, {0.25f, 1.25f, 0.6f}, PatCardioid, false);
            P.mics[0].pitchDeg = P.mics[1].pitchDeg = -80; break;  // close inside the lid
        case 4: put(0, {9.0f, 2.5f, -2.0f}, PatOmni); put(1, {9.0f, 2.5f, 3.0f}, PatOmni); break;          // far hall
    }
    if (P.room.micMode != MicPair) {
        MicParams& a = P.mics[0];
        const MicParams& b = P.mics[1];
        a.x = 0.5f * (a.x + b.x); a.y = 0.5f * (a.y + b.y); a.z = 0.5f * (a.z + b.z);
        a.yawDeg = 0.5f * (a.yawDeg + b.yawDeg); a.pitchDeg = 0.5f * (a.pitchDeg + b.pitchDeg);
        if (P.room.micMode == MicSingleStereo && a.pattern == PatOmni) a.pattern = PatCardioid;  // XY needs directional capsules
    }
    for (auto& m : P.mics) {
        m.x = std::clamp(m.x, 0.1f, P.room.W - 0.1f);
        m.z = std::clamp(m.z, 0.1f, P.room.D - 0.1f);
        m.y = std::clamp(m.y, 0.1f, P.room.H - 0.1f);
    }
}

// ------------------------------------------------------------------ panels
static void tabStrings(App& app) {
    StringParams& s = app.params.str;
    ImGui::SeparatorText(tr("調律"));
    sliderF(tr("A4 周波数 [Hz]"), &s.a4Hz, 415, 466, "%.1f");
    sliderF(tr("ストレッチ調律"), &s.stretch, 0, 2, "%.2f", tr("低音を低め・高音を高めに取る調律の量 (1 = 標準)"));
    sliderF(tr("ユニゾンのずれ [cent]"), &s.unisonDetuneCents, 0, 5, "%.2f", tr("同じ鍵の2-3本の弦のピッチ差。うなり・二段減衰の元"));
    sliderF(tr("調律の狂い [cent]"), &s.tuningErrorCents, 0, 100, "%.1f",
            tr("長く調律していないピアノ。鍵ごとに音程がばらばらにずれ、同じ鍵の弦どうしもずれる (0 = 調律したて)"));
    ImGui::SeparatorText(tr("弦の設計"));
    sliderF(tr("張力 倍率"), &s.tensionScale, 0.5f, 1.6f, "%.2f", tr("設計張力。線密度と剛性(非調和性)が変わる"));
    sliderF(tr("剛性(非調和性) 倍率"), &s.inharmScale, 0, 4, "%.2f", tr("弦の曲げ剛性。倍音が高くずれる量"));
    const char* modes[] = {tr("実機 (1/2/3本)"), tr("1本 (軽量)"), tr("最大2本")};
    ImGui::Combo(tr("弦の本数"), &s.stringsMode, modes, 3);
    ImGui::SeparatorText(tr("減衰"));
    sliderF(tr("減衰時間 倍率"), &s.t60Scale, 0.1f, 4, "%.2f", tr("基音の T60 (残響時間) の倍率"));
    sliderF(tr("高域の損失"), &s.hfDamp, 0, 4, "%.2f", tr("周波数依存損失 (sigma1)。大きいほど高音が早く消える"));
    sliderF(tr("低音の倍音の損失"), &s.bassLoss, 0, 2, "%.2f", tr("低音の高い倍音だけを早く減衰させる駒への損失。上げると弾いた弦のような短い音 (琴のよう) になります。0 で無効"));
    ImGui::SeparatorText(tr("数値計算"));
    sliderI(tr("最大格子点数"), &s.maxPoints, 16, 1024, tr("差分法の空間分割数の上限。大きいほど高精度だがCPU負荷増"));
    ImGui::SeparatorText(tr("共鳴"));
    sliderF(tr("駒の結合"), &s.bridgeCoupling, 0, 1, "%.2f", tr("駒(響板)の動きを弦に戻す量。共鳴弦の駆動源"));
    ImGui::Checkbox(tr("共鳴弦シミュレーション (ペダル時に全弦)"), &s.sympathetic);
    sliderF(tr("弦どうしの駒での結合"), &s.unisonCoupling, 0, 0.9f, "%.2f",
            tr("弦の損失のうち、同じ鍵の弦が共有する駒を通る割合。大きいほど二段減衰(速い初期減衰+長い余韻)とうなりが強くなります (Weinreich 1977)"));
    ImGui::Checkbox(tr("2方向の横振動 (垂直+水平)"), &s.twoPolarizations);
    tip(tr("弦の水平方向の振動も計算します。駒は水平方向に動きにくいので長い余韻になり、駒の斜めの動きで垂直方向と結合して、1本の弦でも二段減衰とうなりが出ます (Weinreich 1977)。CPU 負荷が増えます"));
    ImGui::BeginDisabled(!s.twoPolarizations);
    sliderF(tr("垂直-水平の結合"), &s.polCoupling, 0, 0.95f, "%.2f", tr("駒の斜めの動きによる2方向の結合。大きいほど余韻が響板に伝わり、うなりが強くなります"));
    sliderF(tr("ハンマーの水平成分"), &s.polHammer, 0, 0.5f, "%.2f", tr("打弦方向のずれ。水平方向の振動の初期量"));
    ImGui::EndDisabled();
    sliderF(tr("縦振動 (ファントム倍音)"), &s.longitudinal, 0, 4, "%.2f",
            tr("弦の張力変動による縦波。低音の強打で金属的な倍音 (f_i + f_j) が加わります (Bank & Sujbert 2005)"));
    tip(tr("ダンパーペダル中、ダンパーの上がった全ての弦を同時計算します (重い)"));

    ImGui::SeparatorText(tr("鍵の詳細"));
    ImGui::SliderInt(tr("鍵"), &app.selectedKey, 0, kNumKeys - 1, noteName(app.selectedKey).c_str());
    KeyPhysics kp = app.engine->keyPhysics(app.selectedKey);
    auto cs = app.engine->keyCoeffs(app.selectedKey);
    if (ImGui::BeginTable("kp", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV)) {
        auto row = [](const char* a, const char* fmt, double v) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(a);
            ImGui::TableNextColumn(); ImGui::Text(fmt, v);
        };
        row(tr("基音 f0"), "%.3f Hz", kp.f0[0]);
        row(tr("弦長 L"), "%.3f m", kp.L);
        row(tr("張力 T"), "%.0f N", kp.T);
        row(tr("線密度 mu"), "%.2f g/m", kp.mu * 1000);
        row(tr("非調和性 B"), "%.2e", kp.B);
        row(tr("T60 (基音)"), "%.2f s", kp.t60);
        row(tr("打弦点"), "%.3f L", kp.alpha);
        row(tr("ハンマー質量/弦"), "%.2f g", kp.hammerM * 1000);
        row(tr("フェルト硬さ K"), "%.2e", kp.hammerK);
        row(tr("フェルト指数 p"), "%.2f", kp.hammerP);
        row(tr("弦の本数"), "%.0f", (double)kp.nStrings);
        for (size_t i = 0; i < cs.size(); ++i) {
            char lab[64];
            snprintf(lab, sizeof(lab), tr("弦%zu 格子/倍速"), i + 1);
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(lab);
            ImGui::TableNextColumn(); ImGui::Text(tr("N=%d  x%d  (実現f0 %.3f Hz)"), cs[i].N, cs[i].os, cs[i].fitF0);
        }
        ImGui::EndTable();
    }
}

static void tabHammer(App& app) {
    HammerParams& h = app.params.ham;
    ImGui::SeparatorText(tr("フェルト (Stulov モデル F = K(x^p + a dx^p/dt))"));
    sliderF(tr("質量 倍率"), &h.massScale, 0.3f, 3, "%.2f");
    sliderF(tr("硬さ 倍率"), &h.hardnessScale, 0.05f, 10, "%.2f", nullptr, ImGuiSliderFlags_Logarithmic);
    sliderF(tr("非線形指数 p の加算"), &h.exponentOffset, -1, 1.5f, "%+.2f", tr("大きいほど強打で急に明るくなる"));
    sliderF(tr("ヒステリシス倍率"), &h.hysteresis, 0, 5, "%.2f", tr("フェルトの粘弾性 (エネルギー損失)"));
    ImGui::SeparatorText(tr("形状と位置"));
    sliderF(tr("打弦位置 (低音側)"), &h.strikePos, 0.05f, 0.3f, "%.3f L", tr("弦長に対する打点。1/7〜1/9付近が標準"));
    sliderF(tr("接触幅 [mm]"), &h.widthMM, 2, 30, "%.1f");
    ImGui::SeparatorText(tr("アクション"));
    sliderF(tr("最小速度 [m/s]"), &h.vMin, 0.1f, 2, "%.2f", tr("ベロシティ1 のときのハンマー速度"));
    sliderF(tr("最大速度 [m/s]"), &h.vMax, 1, 10, "%.2f", tr("ベロシティ127 のときのハンマー速度"));
    sliderF(tr("ベロシティ曲線"), &h.velCurve, 0.5f, 3, "%.2f");
    sliderF(tr("ハンマー移動距離 [mm]"), &h.flightMM, 20, 60, "%.1f", tr("静止位置から弦までの自由飛行距離"));
    sliderF(tr("バックチェック位置 [mm]"), &h.checkMM, 5, 40, "%.1f");
    sliderF(tr("打鍵ノイズ"), &h.actionNoise, 0, 2, "%.2f", tr("鍵(質量+アクションの慣性)がフロントレールのフェルトに当たり、キーベッド(板の振動モード)→ケース→響板へ。物理計算。0 で無効"));
    sliderF(tr("鍵盤を離す音"), &h.releaseNoise, 0, 2, "%.2f", tr("離した鍵がバックレールのクロスに落ちる衝突と、ダンパー(質量+フェルト)が弦の上に落ちる衝突を物理計算。0 で無効"));
    sliderF(tr("ペダルの音"), &app.params.dmp.pedalNoise, 0, 2, "%.2f",
            tr("ペダルのレバーがフェルトのストッパーに当たる衝突 (ペダル支柱の梁の振動モード→ケース→響板)、シフトペダルでアクション全体がストッパーに当たる衝突。0 で無効"));
    ImGui::SeparatorText(tr("演奏"));
    ImGui::SliderInt(tr("マウス/PCキーのベロシティ"), &app.liveVel, 1, 127);
}

static void tabDamper(App& app) {
    DamperParams& d = app.params.dmp;
    sliderF(tr("ダンパー時 T60 (低音) [s]"), &d.t60Bass, 0.05f, 3, "%.2f");
    sliderF(tr("ダンパー時 T60 (高音) [s]"), &d.t60Treble, 0.02f, 2, "%.2f");
    sliderF(tr("フェルト接触時間 [ms]"), &d.rampMs, 2, 200, "%.0f");
    ImGui::SliderInt(tr("ダンパーの最上鍵"), &d.lastDampedKey, 40, 87, noteName(d.lastDampedKey).c_str());
    tip(tr("これより上の鍵にはダンパーが無い (実機ではF6付近まで)"));
    ImGui::SeparatorText(tr("ペダル (手動)"));
    static bool sus = false, sost = false, soft = false;
    if (ImGui::Checkbox(tr("ダンパー(サステイン)ペダル"), &sus)) app.engine->livePedal(64, sus ? 127 : 0);
    if (ImGui::Checkbox(tr("ソステヌートペダル"), &sost)) app.engine->livePedal(66, sost ? 127 : 0);
    if (ImGui::Checkbox(tr("ソフト(ウナコルダ)ペダル"), &soft)) app.engine->livePedal(67, soft ? 127 : 0);
    ImGui::TextDisabled(tr("左Shiftキーでもダンパーペダル"));
    if (app.haveFrame) {
        ImGui::ProgressBar(app.frame.sustain, ImVec2(-1, 0), tr("サステイン"));
        ImGui::ProgressBar(app.frame.sost, ImVec2(-1, 0), tr("ソステヌート"));
        ImGui::ProgressBar(app.frame.soft, ImVec2(-1, 0), tr("ソフト"));
    }
}

static void tabSoundboard(App& app) {
    SoundboardParams& s = app.params.sb;
    ImGui::SeparatorText(tr("直交異方性板 (スプルース)"));
    sliderF(tr("板厚 [mm]"), &s.thicknessMM, 4, 16, "%.1f");
    sliderF(tr("密度 [kg/m3]"), &s.density, 300, 600, "%.0f");
    sliderF(tr("ヤング率 木目方向 [Pa]"), &s.Ex, 5e9f, 20e9f, "%.2e");
    sliderF(tr("ヤング率 横方向 [Pa]"), &s.Ey, 0.2e9f, 4e9f, "%.2e");
    sliderF(tr("補強(リブ・クラウン) 倍率"), &s.stiffnessScale, 1, 50, "%.1f", tr("境界・響棒・クラウンによる剛性増加"));
    ImGui::SeparatorText(tr("損失・放射"));
    sliderF(tr("損失係数 eta"), &s.lossFactor, 0.002f, 0.1f, "%.3f");
    sliderF(tr("高域の損失増加"), &s.lossHF, 0, 3, "%.2f");
    sliderF(tr("放射 倍率"), &s.radiation, 0.1f, 4, "%.2f");
    sliderF(tr("高域の直接放射"), &s.hfDirect, 0, 4, "%.2f", tr("モード計算範囲より上の帯域を補う駒からの広帯域放射"));
    sliderF(tr("リブによる高域の減衰 [Hz]"), &s.ribRolloffHz, 0, 10000, "%.0f",
            tr("この周波数より上で駒の動きやすさが下がります (響棒による振動の局在化・駒インピーダンスの上昇)。0 で無効。下げるほど丸い音"));
    sliderF(tr("低音の打ち消し [Hz]"), &s.dipoleHz, 0, 600, "%.0f", tr("響板の表と裏の音が打ち消し合って、これより低い音が弱くなります。0 で無効 (低音がこもる)"));
    sliderF(tr("コインシデンス以下の放射の傾き"), &s.radSlope, 0.5f, 4, "%.1f",
            tr("響板の放射効率がコインシデンス周波数より下でどれだけ落ちるか (1/(1+(fc/f)^n))。大きいほど高音の基音が弱く細い音"));
    ImGui::SeparatorText(tr("整音 (鍵ごとの鳴り方の均一化)"));
    VoicingParams& v = app.params.voice;
    ImGui::Checkbox(tr("整音を使う"), &v.enabled);
    ImGui::SameLine();
    ImGui::Checkbox(tr("楽器を変えたら自動でやり直す"), &v.autoVoice);
    sliderF(tr("低音と高音のバランス"), &v.balanceDb, -12, 12, "%+.0f dB", tr("目標カーブの傾き。+ で低音が太く高音が控えめに"));
    if (app.voiceBusy) {
        ImGui::ProgressBar(app.voiceProgress, ImVec2(-1, 0), tr("整音中..."));
    } else if (ImGui::Button(tr("今すぐ整音する"))) {
        app.voiceForce = true;
    }
    if (v.valid) {
        float g[kNumKeys];
        for (int k = 0; k < kNumKeys; ++k) g[k] = v.gainDb[k];
        ImGui::PlotHistogram("##vg", g, kNumKeys, 0, tr("鍵ごとの補正 [dB] (左=低音)"), -20, 30, ImVec2(-1, 70));
    } else {
        ImGui::TextDisabled(tr("(まだ整音していません)"));
    }
    ImGui::SeparatorText(tr("モード解析"));
    sliderF(tr("最大周波数 [Hz]"), &s.maxFreqHz, 1000, 12000, "%.0f");
    sliderI(tr("最大モード数"), &s.maxModes, 20, 1500);
    auto st = app.engine->stats();
    ImGui::Text(tr("モード数 %d / 最低モード %.1f Hz"), st.modes, st.lowestMode);
}

static void tabRoom(App& app) {
    RoomParams& r = app.params.room;
    ImGui::SeparatorText(tr("部屋 (直方体・鏡像法 + 統計的残響)"));
    sliderF(tr("幅 W [m]"), &r.W, 3, 50, "%.1f");
    sliderF(tr("高さ H [m]"), &r.H, 2.2f, 25, "%.1f");
    sliderF(tr("奥行き D [m]"), &r.D, 3, 60, "%.1f");
    const char* wallNames[6] = {tr("床"), tr("天井"), tr("左壁"), tr("右壁"), tr("前壁"), tr("後壁")};
    for (int w = 0; w < 6; ++w) {
        ImGui::PushID(w);
        if (ImGui::BeginCombo(wallNames[w], tr(kMaterials[r.material[w]].name))) {
            for (int m = 0; m < kNumMaterials; ++m)
                if (ImGui::Selectable(tr(kMaterials[m].name), r.material[w] == m)) r.material[w] = m;
            ImGui::EndCombo();
        }
        ImGui::PopID();
    }
    sliderF(tr("吸音 倍率"), &r.absorbScale, 0.1f, 4, "%.2f");
    sliderI(tr("鏡像の次数"), &r.order, 0, 30, tr("反射を何回まで厳密に追跡するか"));
    ImGui::Checkbox(tr("後期残響 (統計モデル)"), &r.lateTail);
    sliderF(tr("IR の最大長 [s]"), &r.maxIRSec, 0.3f, 8, "%.1f");
    sliderF(tr("気温 [C]"), &r.tempC, -10, 40, "%.1f", tr("音速 c = 331.3 + 0.606 T"));
    sliderF(tr("湿度 [%]"), &r.humidity, 10, 100, "%.0f", tr("空気吸収 (高域)"));
    ImGui::SeparatorText(tr("ピアノ"));
    sliderF("X [m]", &r.pianoX, 0.5f, r.W - 0.5f, "%.2f");
    sliderF("Z [m]", &r.pianoZ, 0.5f, r.D - 0.5f, "%.2f");
    sliderF(tr("向き [deg]"), &r.pianoYawDeg, -180, 180, "%.0f");
    sliderF(tr("蓋の角度 [deg]"), &r.lidAngleDeg, 0, 50, "%.0f", tr("蓋による反射・遮蔽を音響計算に反映"));
    ImGui::SeparatorText(tr("俯瞰図"));
    drawRoomMap(app);
    std::shared_ptr<IRSet> ir;
    {
        std::lock_guard<std::mutex> lk(app.irMtx);
        ir = app.ir;
    }
    ImGui::SeparatorText(tr("インパルス応答"));
    if (app.irBusy) ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), tr("計算中..."));
    if (ir) {
        ImGui::Text(tr("鏡像数 %d, 混合時間 %.0f ms, 長さ %.2f s, 計算 %.0f ms"), ir->images, ir->tMix * 1000, ir->len / (double)ir->fs, ir->computeMs);
        ImGui::Text(tr("直接音の遅延 L %.1f ms / R %.1f ms"), ir->directDelayMs[0], ir->directDelayMs[1]);
        if (ImGui::BeginTable("rt", kNumBands + 1, ImGuiTableFlags_Borders)) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted("Hz");
            for (int b = 0; b < kNumBands; ++b) { ImGui::TableNextColumn(); ImGui::Text("%.0f", kBandHz[b]); }
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted("RT60");
            for (int b = 0; b < kNumBands; ++b) { ImGui::TableNextColumn(); ImGui::Text("%.2f", ir->rt60[b]); }
            ImGui::EndTable();
        }
        if (!ir->envelopeDb[0].empty()) {
            ImGui::PlotLines("##envL", ir->envelopeDb[0].data(), (int)ir->envelopeDb[0].size(), 0, tr("IR エンベロープ (L, dB)"), -90, 0,
                             ImVec2(-1, 90));
        }
    }
}

static void tabMics(App& app) {
    Params& P = app.params;
    micModeUI(P);
    ImGui::SeparatorText(tr("プリセット"));
    if (ImGui::Button(tr("客席 AB"))) micPreset(P, 0);
    ImGui::SameLine();
    if (ImGui::Button("ORTF")) micPreset(P, 1);
    ImGui::SameLine();
    if (ImGui::Button(tr("奏者の耳"))) micPreset(P, 2);
    ImGui::SameLine();
    if (ImGui::Button(tr("蓋の中"))) micPreset(P, 3);
    ImGui::SameLine();
    if (ImGui::Button(tr("ホール後方"))) micPreset(P, 4);
    const int nMicUI = P.room.micMode == MicPair ? kNumMics : 1;
    for (int m = 0; m < nMicUI; ++m) {
        MicParams& mp = P.mics[m];
        ImGui::PushID(m);
        ImGui::SeparatorText(nMicUI == 1 ? tr("マイク") : (m == 0 ? tr("マイク L") : tr("マイク R")));
        sliderF("X [m]", &mp.x, 0.1f, P.room.W - 0.1f, "%.2f");
        sliderF(tr("高さ Y [m]"), &mp.y, 0.1f, P.room.H - 0.1f, "%.2f");
        sliderF("Z [m]", &mp.z, 0.1f, P.room.D - 0.1f, "%.2f");
        ImGui::Combo(tr("指向性"), &mp.pattern, trList(kPatternNames).data(), PatCount);
        ImGui::Checkbox(tr("ピアノに自動で向ける"), &mp.autoAim);
        if (!mp.autoAim) {
            sliderF(tr("方位 [deg]"), &mp.yawDeg, -180, 180, "%.0f");
            sliderF(tr("仰角 [deg]"), &mp.pitchDeg, -90, 90, "%.0f");
        }
        sliderF(tr("ゲイン [dB]"), &mp.gainDb, -24, 24, "%.1f");
        ImGui::PopID();
    }
    ImGui::SeparatorText(tr("俯瞰図"));
    drawRoomMap(app);
}

static void tabOutput(App& app) {
    OutputParams& o = app.params.out;
    sliderF(tr("出力ゲイン [dB]"), &o.gainDb, -40, 30, "%.1f");
    sliderF(tr("0dBFS の音圧 [Pa]"), &o.fullScalePa, 0.1f, 50, "%.2f", tr("物理的な音圧をデジタル値に変換する基準"), ImGuiSliderFlags_Logarithmic);
    sliderF(tr("部屋の音の割合"), &o.roomMix, 0, 1, "%.2f", tr("0 = 響板の直接音のみ (無響), 1 = マイク位置の音"));
    ImGui::Checkbox(tr("リミッター"), &o.limiter);
    ImGui::SeparatorText(tr("エンジン"));
    auto st = app.engine->stats();
    ImGui::Text(tr("サンプルレート %d Hz / ブロック %d"), app.engine->sampleRate(), app.engine->blockSize());
    ImGui::Text("%s", app.audioInfo.c_str());
    ImGui::Text(tr("発音中の鍵 %d / 弦 %d"), st.activeNotes, st.activeStrings);
    ImGui::Text(tr("差分格子点 %lld 点 x 48000 回/秒 = %.1f M点/秒"), st.gridPoints, st.gridPoints * 0.048);
    char b[64];
    snprintf(b, sizeof(b), tr("CPU負荷 %.0f%%"), st.load * 100);
    ImGui::ProgressBar(std::min(1.0f, st.load), ImVec2(-1, 0), b);
    ImGui::ProgressBar(st.peakL, ImVec2(-1, 0), "L");
    ImGui::ProgressBar(st.peakR, ImVec2(-1, 0), "R");
    ImGui::SeparatorText(tr("MIDI 入力 (外部キーボード)"));
    auto devs = MidiIn::devices();
    int cur = app.midiIn.current();
    if (ImGui::BeginCombo(tr("デバイス"), cur >= 0 && cur < (int)devs.size() ? devs[cur].c_str() : tr("(なし)"))) {
        if (ImGui::Selectable(tr("(なし)"), cur < 0)) app.midiIn.close();
        for (int i = 0; i < (int)devs.size(); ++i)
            if (ImGui::Selectable(devs[i].c_str(), cur == i)) app.midiIn.open(i, app.engine);
        ImGui::EndCombo();
    }
}

static void flyCameraUI(App& app) {
    ImGui::Checkbox(tr("自由移動カメラ (WASD)"), &app.flyMode);
    tip(tr("F2 で切り替え。W/A/S/D: 移動、E/Q: 上下、Shift: 速く、左右どちらかのドラッグ: 見回す、ホイール: 移動の速さ。この間は PC キーボードで演奏できません"));
    if (app.flyMode) sliderF(tr("移動の速さ [m/s]"), &app.flySpeed, 0.05f, 20, "%.2f", nullptr, ImGuiSliderFlags_Logarithmic);
}

static void tabView(App& app) {
    sliderF(tr("弦の振幅の強調"), &app.scene.stringGain, 1, 2000, tr("%.0f 倍"), tr("シミュレーションの弦の変位を何倍に拡大して描くか (1 = 実寸)"),
            ImGuiSliderFlags_Logarithmic);
    sliderF(tr("描画上の最大振幅 [mm]"), &app.scene.stringMaxMM, 0, 30, "%.1f", tr("拡大した振幅をこの値で滑らかに頭打ちにします (0 = 制限なし)"));
    ImGui::Checkbox(tr("部屋を表示"), &app.scene.showRoom);
    ImGui::Checkbox(tr("マイクを表示"), &app.scene.showMics);
    ImGui::Checkbox(tr("音源ゾーン(と蓋の鏡像)を表示"), &app.scene.showSources);
    ImGui::Checkbox(app.params.ham.pianoType == PianoUpright ? tr("蓋と前板を表示 (外すとアクションが見えます)") : tr("蓋を表示"), &app.scene.showLid);
    ImGui::SeparatorText(tr("カメラ"));
    const char* names[] = {tr("全体"), tr("鍵盤"), tr("ハンマー"), tr("弦(上から)"), tr("部屋")};
    for (int i = 0; i < 5; ++i) {
        if (i) ImGui::SameLine();
        if (ImGui::Button(names[i])) app.renderer->focusPiano(app.params, i);
    }
    flyCameraUI(app);
    ImGui::TextDisabled(tr("左ドラッグ: 回転 / 右ドラッグ: 移動 / ホイール: ズーム\n3Dの鍵盤をクリックで発音"));
}

static std::string mmss(double t) {
    char b[32];
    int m = (int)(t / 60);
    snprintf(b, sizeof(b), "%d:%04.1f", m, t - m * 60);
    return b;
}

static void tabExportVideo(App& app) {
    ImGui::SeparatorText(tr("動画 (MP4)"));
    ImGui::TextWrapped(tr("現在のカメラ視点の3D表示と物理シミュレーションの音を MP4 (H.264 + AAC) に書き出します。実時間ではなく1コマずつ計算するので、重い設定でもコマ落ちしません。"));
    auto song = app.engine->song();
    const float len = song ? (float)song->length : 0.0f;
    if (!song) {
        ImGui::TextDisabled(tr("曲が読み込まれていません"));
        return;
    }
    if (app.videoEnd < 0 || app.videoEnd > len) app.videoEnd = len;
    app.videoStart = std::clamp(app.videoStart, 0.0f, app.videoEnd);
    const float now = app.haveFrame ? (float)app.frame.songTime : (float)app.engine->songTime();
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.55f);
    ImGui::SliderFloat(tr("開始 [s]"), &app.videoStart, 0, std::max(len, 0.01f), "%.2f");
    tip(tr("書き出す区間の始め (曲の時刻)。Ctrl+クリックで数値入力"));
    ImGui::SameLine();
    if (ImGui::Button(tr("現在位置##vs"))) app.videoStart = std::min(now, app.videoEnd);
    tip(tr("再生位置を開始にします"));
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.55f);
    ImGui::SliderFloat(tr("終了 [s]"), &app.videoEnd, 0, std::max(len, 0.01f), "%.2f");
    tip(tr("書き出す区間の終わり (曲の時刻)。ここで鍵盤を離し、後は余韻だけになります。Ctrl+クリックで数値入力"));
    ImGui::SameLine();
    if (ImGui::Button(tr("現在位置##ve"))) app.videoEnd = std::max(now, app.videoStart);
    tip(tr("再生位置を終了にします"));
    if (app.videoEnd < app.videoStart) app.videoEnd = app.videoStart;
    if (ImGui::Button(tr("曲全体"))) { app.videoStart = 0; app.videoEnd = len; }
    ImGui::SameLine();
    const double dur = (app.videoEnd - app.videoStart) / std::max(0.05f, app.params.out.tempo) + app.videoTail;
    ImGui::Text(tr("%s - %s  (動画の長さ %s)"), mmss(app.videoStart).c_str(), mmss(app.videoEnd).c_str(), mmss(dur).c_str());
    ImGui::SliderFloat(tr("助走 [s]"), &app.videoPreroll, 0, 10, "%.1f");
    tip(tr("開始より前から計算だけしておく時間。開始の時点で鳴っている音やペダルの響きが自然につながります"));
    ImGui::SliderFloat(tr("終了後の余韻 [s]"), &app.videoTail, 0, 15, "%.1f");
    tip(tr("終了の後に録る時間。最後の2秒でフェードアウトします"));
    const char* resN[] = {"1280 x 720 (720p)", "1920 x 1080 (1080p)", "2560 x 1440 (1440p)", "3840 x 2160 (4K)"};
    ImGui::Combo(tr("解像度"), &app.videoRes, resN, 4);
    int fi = app.videoFps == 60 ? 2 : (app.videoFps == 24 ? 0 : 1);
    const char* fpsN[] = {"24 fps", "30 fps", "60 fps"};
    const int fpsV[] = {24, 30, 60};
    if (ImGui::Combo(tr("フレームレート"), &fi, fpsN, 3)) app.videoFps = fpsV[fi];
    ImGui::Checkbox(tr("アンチエイリアス (2倍で描画して縮小)"), &app.videoSupersample);
    std::string p = app.videoPath.empty() ? tr("(未設定)") : toUtf8(app.videoPath);
    ImGui::Text(tr("保存先: %s"), p.c_str());
    if (ImGui::Button(tr("保存先を選ぶ...##video"))) {
        auto np = fileDialog(app.hwnd, true, L"MP4 (*.mp4)\0*.mp4\0", L"mp4");
        if (!np.empty()) app.videoPath = np;
    }
    ImGui::TextDisabled(tr("カメラ・表示設定は書き出し開始時のものを使います"));
    bool running = app.videoSt && !app.videoSt->done;
    if (!running) {
        if (ImGui::Button(tr("動画の書き出し開始"), ImVec2(-1, 32))) app.startVideoExport();
    } else {
        if (ImGui::Button(tr("キャンセル##video"), ImVec2(-1, 32))) app.videoSt->cancel = true;
    }
    if (app.videoSt) {
        char b[96];
        snprintf(b, sizeof(b), tr("%.0f%%  (%.2f 倍速)"), app.videoSt->progress * 100, app.videoSt->speedX.load());
        ImGui::ProgressBar(app.videoSt->progress, ImVec2(-1, 0), b);
        ImGui::TextWrapped("%s", app.videoSt->message.c_str());
    }
}

static void tabExport(App& app) {
    ImGui::SeparatorText(tr("音声 (WAV)"));
    ImGui::TextWrapped(tr("読み込んだ曲を実時間より速くWAVへ書き出します。GPU モードでは全ての弦を GPU の計算シェーダで並列計算します。"));
    std::string p = app.exportPath.empty() ? tr("(未設定)") : toUtf8(app.exportPath);
    ImGui::Text(tr("保存先: %s"), p.c_str());
    if (ImGui::Button(tr("保存先を選ぶ..."))) {
        auto np = fileDialog(app.hwnd, true, L"WAV (*.wav)\0*.wav\0", L"wav");
        if (!np.empty()) app.exportPath = np;
    }
    int rates[] = {44100, 48000, 96000};
    int ri = app.exportRate == 44100 ? 0 : (app.exportRate == 96000 ? 2 : 1);
    const char* rn[] = {"44.1 kHz", "48 kHz", "96 kHz"};
    if (ImGui::Combo(tr("サンプルレート"), &ri, rn, 3)) app.exportRate = rates[ri];
    int bi = app.exportBits == 16 ? 0 : (app.exportBits == 32 ? 2 : 1);
    const char* bn[] = {"16 bit", "24 bit", "32 bit float"};
    int bits[] = {16, 24, 32};
    if (ImGui::Combo(tr("ビット深度"), &bi, bn, 3)) app.exportBits = bits[bi];
    ImGui::Checkbox(tr("ノーマライズ (-1 dBFS)"), &app.exportNormalize);
    ImGui::SliderFloat(tr("曲後の余韻 [s]"), &app.exportTail, 0, 15, "%.1f");
    int dev = app.exportGpu ? 1 : 0;
    ImGui::RadioButton(tr("CPU (マルチスレッド)"), &dev, 0);
    ImGui::SameLine();
    ImGui::RadioButton(tr("GPU (Direct3D 11 計算シェーダ)"), &dev, 1);
    app.exportGpu = dev == 1;
    if (app.exportGpu) ImGui::TextColored(ImVec4(1, 0.8f, 0.4f, 1), tr("GPU では「駒での弦の結合」「2方向の横振動」「縦振動」は計算されません"));
    bool running = app.renderSt && !app.renderSt->done;
    if (!running) {
        if (ImGui::Button(tr("書き出し開始"), ImVec2(-1, 32))) app.startExport();
    } else {
        if (ImGui::Button(tr("キャンセル"), ImVec2(-1, 32))) app.renderSt->cancel = true;
    }
    if (app.renderSt) {
        char b[96];
        snprintf(b, sizeof(b), tr("%.0f%%  (%.2f 倍速)"), app.renderSt->progress * 100, app.renderSt->speedX.load());
        ImGui::ProgressBar(app.renderSt->progress, ImVec2(-1, 0), b);
        if (!app.renderSt->backend.empty()) ImGui::Text(tr("計算デバイス: %s"), app.renderSt->backend.c_str());
        ImGui::TextWrapped("%s", app.renderSt->message.c_str());
    }
    tabExportVideo(app);
}

// ------------------------------------------------------------------ presets & simple mode
std::wstring App::presetDir() const {
    wchar_t buf[MAX_PATH];
    DWORD n = GetModuleFileNameW(nullptr, buf, MAX_PATH);
    std::filesystem::path p(std::wstring(buf, n));
    return (p.parent_path() / L"presets").wstring();
}

void App::scanPresets() {
    userPresets.clear();
    std::error_code ec;
    for (auto& e : std::filesystem::directory_iterator(presetDir(), ec))
        if (e.is_regular_file() && e.path().extension() == L".phyano") userPresets.push_back(e.path().stem().wstring());
    std::sort(userPresets.begin(), userPresets.end());
    presetsScanned = true;
}

void App::applyLoadedParams(const Params& p, const std::string& label) {
    OutputParams keep = params.out;
    params = p;
    params.out.tempo = keep.tempo;
    params.out.simSpeed = keep.simSpeed;
    params.out.muteSlowmo = keep.muteSlowmo;
    macroBase = params;
    for (auto& m : macros) m = 0;
    if (params.voice.valid) voiceFor = params;
    presetLabel = label;
    status = tr("プリセット: ") + label;
}

static bool sameParams(const Params& a, const Params& b) {
    return a.str == b.str && a.ham == b.ham && a.dmp == b.dmp && a.sb == b.sb && a.room == b.room && a.mics == b.mics;
}

static void presetBar(App& app) {
    if (!app.presetsScanned) app.scanPresets();
    int mode = app.simpleMode ? 0 : 1;
    ImGui::RadioButton(tr("かんたん"), &mode, 0);
    ImGui::SameLine();
    ImGui::RadioButton(tr("詳細"), &mode, 1);
    app.simpleMode = mode == 0;
    ImGui::SameLine();
    int type = app.params.ham.pianoType;
    const char* types[] = {tr("グランド: Steinway D (274 cm)"), tr("アップライト: Steinway K-132 (132 cm)")};
    ImGui::SetNextItemWidth(-1);
    if (ImGui::Combo("##type", &type, types, 2)) app.params.ham.pianoType = type;
    tip(tr("ピアノの種類。公開されている寸法と弦の設計をもとにした独自のモデルで、メーカーとは関係ありません"));

    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 120);
    if (ImGui::BeginCombo("##preset", tr(app.presetLabel.c_str()), ImGuiComboFlags_HeightLarge)) {
        ImGui::SeparatorText(tr("組み込み"));
        for (auto& bp : builtinPresets()) {
            if (ImGui::Selectable(tr(bp.name))) {
                Params p;
                bp.apply(p);
                app.applyLoadedParams(p, bp.name);
            }
            tip(tr(bp.desc));
        }
        ImGui::SeparatorText(tr("ユーザー"));
        if (app.userPresets.empty()) ImGui::TextDisabled(tr("(まだありません)"));
        for (auto& u : app.userPresets) {
            std::string name = toUtf8(u);
            if (ImGui::Selectable(name.c_str())) {
                Params p = app.params;
                std::string err;
                if (loadPreset(std::filesystem::path(app.presetDir()) / (u + L".phyano"), p, err)) app.applyLoadedParams(p, name);
                else app.status = tr("読み込み失敗: ") + err;
            }
        }
        ImGui::EndCombo();
    }
    tip(tr("全パラメータのプリセット。ユーザー保存したものも選べます"));
    ImGui::SameLine();
    if (ImGui::Button(tr("保存"), ImVec2(52, 0))) {
        snprintf(app.presetName, sizeof(app.presetName), "%s", tr(app.presetLabel.c_str()));
        ImGui::OpenPopup("savePreset");
    }
    ImGui::SameLine();
    bool isUser = false;
    for (auto& u : app.userPresets)
        if (toUtf8(u) == app.presetLabel) isUser = true;
    ImGui::BeginDisabled(!isUser);
    if (ImGui::Button(tr("削除"), ImVec2(52, 0))) ImGui::OpenPopup("delPreset");
    ImGui::EndDisabled();
    if (ImGui::BeginPopup("savePreset")) {
        ImGui::Text(tr("現在の全パラメータをユーザープリセットとして保存"));
        ImGui::SetNextItemWidth(300);
        if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
        bool enter = ImGui::InputText(tr("名前"), app.presetName, sizeof(app.presetName), ImGuiInputTextFlags_EnterReturnsTrue);
        std::string nm = app.presetName;
        for (char& c : nm)
            if (std::strchr("\\/:*?\"<>|", c)) c = '_';
        bool exists = false;
        for (auto& u : app.userPresets)
            if (toUtf8(u) == nm) exists = true;
        if (exists) ImGui::TextColored(ImVec4(1, 0.75f, 0.3f, 1), tr("同じ名前のプリセットを上書きします"));
        ImGui::BeginDisabled(nm.empty());
        if (ImGui::Button(tr("保存する")) || (enter && !nm.empty())) {
            int wn = MultiByteToWideChar(CP_UTF8, 0, nm.c_str(), -1, nullptr, 0);
            std::wstring w(wn, 0);
            MultiByteToWideChar(CP_UTF8, 0, nm.c_str(), -1, w.data(), wn);
            if (!w.empty() && w.back() == 0) w.pop_back();
            std::string err;
            if (savePreset(std::filesystem::path(app.presetDir()) / (w + L".phyano"), app.params, err)) {
                app.presetLabel = nm;
                app.macroBase = app.params;
                for (auto& m : app.macros) m = 0;
                app.status = tr("保存しました: ") + nm;
                app.scanPresets();
            } else {
                app.status = tr("保存失敗: ") + err;
            }
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button(tr("キャンセル"))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("delPreset")) {
        ImGui::Text(tr("「%s」を削除しますか？ (元に戻せません)"), app.presetLabel.c_str());
        if (ImGui::Button(tr("削除する"))) {
            for (auto& u : app.userPresets)
                if (toUtf8(u) == app.presetLabel) {
                    std::error_code ec;
                    std::filesystem::remove(std::filesystem::path(app.presetDir()) / (u + L".phyano"), ec);
                }
            app.status = tr("削除しました: ") + app.presetLabel;
            app.presetLabel = tr("(未保存)");
            app.scanPresets();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button(tr("やめる"))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    ImGui::Separator();
}

static void tabSimple(App& app) {
    // if details were edited elsewhere, start the macros again from the current state
    // (controls that no macro drives just carry over, so using them leaves the macro sliders alone)
    {
        Params& b = app.macroBase;
        const Params& p = app.params;
        b.str.tuningErrorCents = p.str.tuningErrorCents;
        b.ham.actionNoise = p.ham.actionNoise;
        b.ham.releaseNoise = p.ham.releaseNoise;
        b.dmp.pedalNoise = p.dmp.pedalNoise;
        b.room.micMode = p.room.micMode;
        b.room.xyAngleDeg = p.room.xyAngleDeg;
        b.out = p.out;
        b.voice = p.voice;
    }
    Params expect = applyMacros(app.macroBase, app.macros);
    if (!(expect.mics == app.params.mics)) {
        // microphones moved by hand or by a preset: only the sliders that place them start again
        const float absorb = app.macroBase.room.absorbScale;
        app.macroBase.room = app.params.room;
        app.macroBase.room.absorbScale = absorb;
        app.macroBase.mics = app.params.mics;
        app.macros[MacroRoomSize] = app.macros[MacroMicDistance] = 0;
        expect = applyMacros(app.macroBase, app.macros);
    }
    if (!sameParams(expect, app.params)) {
        app.macroBase = app.params;
        for (auto& m : app.macros) m = 0;
    }
    ImGui::TextWrapped(tr("つまみを動かすと、関係する物理パラメータがまとめて変わります。中央がプリセットの値です。"));
    bool changed = false;
    const float labelW = 118;
    for (int i = 0; i < MacroCount; ++i) {
        const MacroInfo& mi = macroInfo(i);
        if (i == MacroRoomSize) ImGui::SeparatorText(tr("部屋とマイク"));
        else if (i == 0) ImGui::SeparatorText(tr("音色"));
        ImGui::PushID(i);
        ImGui::TextUnformatted(tr(mi.name));
        tip(tr(mi.tip));
        ImGui::SameLine(labelW);
        ImGui::TextDisabled("%s", tr(mi.lo));
        ImGui::SameLine();
        float avail = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(tr(mi.hi)).x - 12;
        ImGui::SetNextItemWidth(std::max(60.0f, avail));
        if (ImGui::SliderFloat("##m", &app.macros[i], -1, 1, "")) changed = true;
        if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0)) { app.macros[i] = 0; changed = true; }
        tip(tr(mi.tip));
        ImGui::SameLine();
        ImGui::TextDisabled("%s", tr(mi.hi));
        ImGui::PopID();
    }
    if (ImGui::Button(tr("つまみを中央に戻す"))) {
        for (auto& m : app.macros) m = 0;
        changed = true;
    }
    if (changed) {
        app.params = applyMacros(app.macroBase, app.macros);
    }
    auto simpleSlider = [&](const char* label, const char* lo, const char* hi, float* v, float a, float b,
                            const char* fmt, const char* help) {
        ImGui::PushID(label);
        ImGui::TextUnformatted(label);
        tip(help);
        ImGui::SameLine(labelW);
        ImGui::TextDisabled("%s", lo);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(std::max(60.0f, ImGui::GetContentRegionAvail().x - 40));
        ImGui::SliderFloat("##v", v, a, b, fmt);
        ImGui::SameLine();
        ImGui::TextDisabled("%s", hi);
        ImGui::PopID();
    };
    simpleSlider(tr("調律の狂い"), tr("調律済"), tr("狂う"), &app.params.str.tuningErrorCents, 0, 100, "%.0f cent",
                 tr("長く調律していないピアノ。鍵ごとに音程がずれ、同じ鍵の弦どうしもずれてうなります"));
    simpleSlider(tr("機械の音"), tr("なし"), tr("多い"), &app.params.ham.actionNoise, 0, 2, "%.2f",
                 tr("鍵盤が底に当たる音・離した鍵が戻る音・ペダルの音をまとめて調整します"));
    app.params.ham.releaseNoise = app.params.ham.actionNoise;
    app.params.dmp.pedalNoise = app.params.ham.actionNoise;
    ImGui::TextUnformatted(tr("低音と高音のバランス"));
    tip(tr("整音(鍵ごとの鳴り方の調整)の目標カーブを傾けます。右で低音が太く、左で高音が明るく"));
    ImGui::SameLine(labelW);
    ImGui::TextDisabled(tr("高音"));
    ImGui::SameLine();
    ImGui::SetNextItemWidth(std::max(60.0f, ImGui::GetContentRegionAvail().x - 40));
    ImGui::SliderFloat("##bal", &app.params.voice.balanceDb, -12, 12, "%+.0f dB");
    ImGui::SameLine();
    ImGui::TextDisabled(tr("低音"));
    ImGui::SeparatorText(tr("聴く位置"));
    micModeUI(app.params);
    const char* mp[] = {tr("客席"), tr("ステレオ近接"), tr("弾き手の耳"), tr("楽器のすぐ近く"), tr("遠く")};
    for (int i = 0; i < 5; ++i) {
        if (i) ImGui::SameLine();
        if (ImGui::Button(mp[i])) micPreset(app.params, i);
    }
    ImGui::SeparatorText(tr("音量・テンポ"));
    sliderF(tr("音量"), &app.params.out.gainDb, -40, 20, "%.0f dB");
    sliderF(tr("部屋の音の割合"), &app.params.out.roomMix, 0, 1, "%.2f", tr("0 = 響板の直接音のみ, 1 = マイク位置の音"));
    ImGui::SeparatorText(tr("カメラ"));
    const char* names[] = {tr("全体"), tr("鍵盤"), tr("ハンマー"), tr("弦"), tr("部屋")};
    for (int i = 0; i < 5; ++i) {
        if (i) ImGui::SameLine();
        if (ImGui::Button(names[i])) app.renderer->focusPiano(app.params, i);
    }
    flyCameraUI(app);
    ImGui::TextDisabled(tr("細かい調整は「詳細」で。プリセットの保存は上の「保存」から。"));
}

// ------------------------------------------------------------------ main UI
void drawUI(App& app, int W, int H, int& vx, int& vy, int& vw, int& vh) {
    float menuH = 0;
    if (ImGui::BeginMainMenuBar()) {
        if (ImGui::BeginMenu(tr("ファイル"))) {
            if (ImGui::MenuItem(tr("MIDIを開く..."), "Ctrl+O")) {
                std::wstring p = fileDialog(app.hwnd, false, L"MIDI (*.mid;*.midi)\0*.mid;*.midi\0All\0*.*\0", L"mid");
                if (!p.empty()) app.loadMidi(p);
            }
            if (ImGui::MenuItem(tr("デモ曲を読み込む"))) app.loadDemo();
            ImGui::Separator();
            if (ImGui::MenuItem(tr("終了"))) PostQuitMessage(0);
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu(tr("表示"))) {
            const char* names[] = {tr("全体"), tr("鍵盤"), tr("ハンマー"), tr("弦(上から)"), tr("部屋")};
            for (int i = 0; i < 5; ++i)
                if (ImGui::MenuItem(names[i])) app.renderer->focusPiano(app.params, i);
            ImGui::Separator();
            ImGui::MenuItem(tr("自由移動カメラ (WASD)"), "F2", &app.flyMode);
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu(tr("設定"))) {
            if (ImGui::BeginMenu("言語 / Language")) {
                const int cur = phy::language();
                if (ImGui::MenuItem("日本語", nullptr, cur == phy::LangJa)) {
                    phy::setLanguage(phy::LangJa);
                    app.settings.lang = phy::LangJa;
                    saveSettings(app.settings);
                }
                if (ImGui::MenuItem("English", nullptr, cur == phy::LangEn)) {
                    phy::setLanguage(phy::LangEn);
                    app.settings.lang = phy::LangEn;
                    saveSettings(app.settings);
                }
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem(tr("起動時に更新を確認"), nullptr, app.settings.checkUpdates)) {
                app.settings.checkUpdates = !app.settings.checkUpdates;
                saveSettings(app.settings);
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu(tr("ヘルプ"))) {
            if (ImGui::MenuItem(tr("操作方法"))) app.showHelp = true;
            if (ImGui::MenuItem(tr("更新を確認..."))) app.startUpdateCheck(true);
            ImGui::Separator();
            if (ImGui::MenuItem(tr("Phyano について"))) app.showAbout = true;
            ImGui::EndMenu();
        }
        menuH = ImGui::GetWindowSize().y;
        ImGui::EndMainMenuBar();
    }
    const ImGuiWindowFlags fixed = ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar |
                                   ImGuiWindowFlags_NoBringToFrontOnFocus;
    // transport bar
    const float barH = 44;
    ImGui::SetNextWindowPos(ImVec2(0, menuH));
    ImGui::SetNextWindowSize(ImVec2((float)W, barH));
    ImGui::Begin("transport", nullptr, fixed | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoScrollbar);
    {
        bool playing = app.engine->isPlaying();
        if (ImGui::Button(playing ? tr("一時停止") : tr("▶ 再生"), ImVec2(84, 0))) playing ? app.engine->pause() : app.engine->play();
        ImGui::SameLine();
        if (ImGui::Button(tr("■ 停止"), ImVec2(70, 0))) app.engine->stop();
        ImGui::SameLine();
        auto song = app.engine->song();
        float len = song ? (float)song->length : 0.0f;
        float t = app.haveFrame ? (float)app.frame.songTime : (float)app.engine->songTime();
        if (app.seekDrag >= 0) t = app.seekDrag;
        ImGui::SetNextItemWidth(std::max(120.0f, W * 0.28f));
        char lab[64];
        snprintf(lab, sizeof(lab), "%d:%04.1f / %d:%02d", (int)t / 60, std::fmod(t, 60.0f), (int)len / 60, (int)len % 60);
        if (ImGui::SliderFloat("##pos", &t, 0, std::max(len, 0.01f), lab)) app.seekDrag = t;
        if (ImGui::IsItemDeactivatedAfterEdit() && app.seekDrag >= 0) {
            app.engine->seek(app.seekDrag);
            app.seekDrag = -1;
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(120);
        sliderF(tr("テンポ"), &app.params.out.tempo, 0.25f, 2.0f, "x%.2f");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(150);
        sliderF(tr("スロー"), &app.params.out.simSpeed, 0.002f, 1.0f, "x%.3f", tr("スローモーション: 物理時間の進む速さ。ハンマーや弦の動きを観察できます"),
                ImGuiSliderFlags_Logarithmic);
        ImGui::SameLine();
        ImGui::Checkbox(tr("スロー時ミュート"), &app.params.out.muteSlowmo);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(110);
        sliderF(tr("音量"), &app.params.out.gainDb, -40, 20, "%.0f dB");
        ImGui::SameLine();
        auto st = app.engine->stats();
        ImGui::Text(tr(" CPU %3.0f%%  弦 %d  オクターブ %+d"), st.load * 100, st.activeStrings, app.octaveShift);
    }
    ImGui::End();
    float top = menuH + barH;
    // left panel
    ImGui::SetNextWindowPos(ImVec2(0, top));
    ImGui::SetNextWindowSize(ImVec2(app.leftWidth, H - top), ImGuiCond_Always);
    ImGui::SetNextWindowSizeConstraints(ImVec2(280, 100), ImVec2(W * 0.6f, (float)H));
    ImGui::Begin("params", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar |
                                        ImGuiWindowFlags_NoBringToFrontOnFocus);
    app.leftWidth = ImGui::GetWindowSize().x;
    presetBar(app);
    if (app.simpleMode) {
        if (ImGui::BeginTabBar("stabs")) {
            if (ImGui::BeginTabItem(tr("かんたん"))) { tabSimple(app); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem(tr("表示"))) { tabView(app); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem(tr("書き出し"))) { tabExport(app); ImGui::EndTabItem(); }
            ImGui::EndTabBar();
        }
    } else if (ImGui::BeginTabBar("tabs", ImGuiTabBarFlags_FittingPolicyScroll)) {
        if (ImGui::BeginTabItem(tr("弦"))) { tabStrings(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("ハンマー"))) { tabHammer(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("ダンパー/ペダル"))) { tabDamper(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("響板"))) { tabSoundboard(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("部屋"))) { tabRoom(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("マイク"))) { tabMics(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("出力"))) { tabOutput(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("表示"))) { tabView(app); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem(tr("書き出し"))) { tabExport(app); ImGui::EndTabItem(); }
        ImGui::EndTabBar();
    }
    ImGui::End();
    // piano roll
    float rx = app.leftWidth;
    ImGui::SetNextWindowPos(ImVec2(rx, H - app.rollHeight));
    ImGui::SetNextWindowSize(ImVec2(W - rx, app.rollHeight), ImGuiCond_Always);
    ImGui::SetNextWindowSizeConstraints(ImVec2(100, 80), ImVec2((float)W, H * 0.7f));
    ImGui::Begin(tr("ピアノロール"), nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar |
                                             ImGuiWindowFlags_NoBringToFrontOnFocus);
    app.rollHeight = ImGui::GetWindowSize().y;
    {
        auto song = app.engine->song();
        ImGui::Text("%s", song ? song->name.c_str() : tr("曲なし — ファイル > MIDIを開く (またはウィンドウにドロップ)"));
        ImGui::SameLine();
        ImGui::Checkbox(tr("追従"), &app.rollFollow);
        ImGui::SameLine();
        ImGui::TextDisabled(tr("ホイール:ズーム  Shift+ホイール:スクロール  クリック:シーク  左端の鍵盤:発音"));
        drawPianoRoll(app);
    }
    ImGui::End();
    // status line
    if (!app.status.empty()) {
        ImGui::SetNextWindowPos(ImVec2(rx + 8, top + 8));
        ImGui::SetNextWindowBgAlpha(0.55f);
        ImGui::Begin("status", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoInputs |
                                            ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
        ImGui::TextUnformatted(app.status.c_str());
        if (app.irBusy) ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), tr("部屋の音響を計算中..."));
        if (app.voiceBusy) ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), tr("整音中... %.0f%%"), app.voiceProgress * 100);
        ImGui::End();
    }
    drawUpdateWindow(app);
    drawAboutWindow(app);
    if (app.showHelp) {
        ImGui::SetNextWindowSize(ImVec2(520, 0), ImGuiCond_Appearing);
        ImGui::Begin(tr("操作方法"), &app.showHelp);
        ImGui::TextWrapped(
            tr("Phyano は弦・ハンマー・ダンパー・響板・部屋をすべて物理モデルで計算するピアノです。\n\n"
               "・MIDI ファイル: メニューまたはウィンドウにドラッグ&ドロップ\n"
               "・Space: 再生/一時停止   ←/→: 5秒シーク\n"
               "・PC キーボード: Z S X D C V G B H N J M , (C4〜) / Q 2 W 3 E R 5 T 6 Y 7 U I (C5〜)\n"
               "・PageUp/PageDown: オクターブ   左Shift: ダンパーペダル\n"
               "・3D 表示: 左ドラッグ回転 / 右ドラッグ移動 / ホイールでズーム / 鍵盤クリックで発音\n"
               "・スロー: 物理時間を遅くしてハンマーの打弦や弦の波の伝わり方を観察\n"
               "・部屋/マイクの変更は自動でインパルス応答を再計算します (鏡像法)\n"
               "・書き出し: CPU または GPU で実時間より速く WAV を生成"));
        ImGui::End();
    }
    vx = (int)rx;
    vy = (int)top;
    vw = W - vx;
    vh = (int)(H - app.rollHeight) - vy;
}
