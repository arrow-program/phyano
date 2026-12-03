// ImGui user interface: transport, parameter panels, piano roll, room map, export.
#pragma once
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../core/engine.h"
#include "../core/offline.h"
#include "../core/preset_io.h"
#include "../core/voicing.h"
#include "../core/room.h"
#include "midi_in.h"
#include "renderer3d.h"
#include "settings.h"
#include "updater.h"
#include "video_export.h"

struct App {
    phy::Params params;
    phy::Params lastSent;
    phy::Engine* engine = nullptr;
    Renderer3D* renderer = nullptr;
    MidiIn midiIn;
    void* hwnd = nullptr;

    // room IR worker
    std::shared_ptr<phy::IRSet> ir;
    std::mutex irMtx;
    std::thread irThread;
    std::atomic<bool> irCancel{false}, irBusy{false};
    double irRequestAt = -1;
    phy::Params irParams;

    // voicing worker
    std::thread voiceThread;
    std::atomic<bool> voiceBusy{false}, voiceCancel{false}, voiceDone{false};
    std::atomic<float> voiceProgress{0};
    phy::Params voiceFor;          // inputs of the table currently in params.voice
    phy::Params voiceRunning;      // inputs of the computation in flight
    phy::VoicingResult voiceRes;
    double voiceRequestAt = -1;
    bool voiceForce = false;
    void pollVoicing(double now);

    // export worker
    std::unique_ptr<phy::RenderStatus> renderSt;
    std::thread renderThread;
    std::wstring exportPath;
    int exportRate = 48000, exportBits = 24;
    bool exportGpu = true, exportNormalize = true;
    float exportTail = 4.0f;

    // video export worker
    std::unique_ptr<phy::RenderStatus> videoSt;
    std::thread videoThread;
    std::wstring videoPath;
    float videoStart = 0, videoEnd = -1;   // song time [s]; end < 0 = end of the song
    float videoPreroll = 3.0f, videoTail = 3.0f;
    int videoRes = 1, videoFps = 30;       // videoRes: index into the resolution table
    bool videoSupersample = true;
    void startVideoExport();

    // view
    SceneInput scene;
    phy::VisualFrame frame{};
    bool haveFrame = false;
    int selectedKey = 39;
    int hoverKey = -1;
    int mouseKey = -1;
    int liveVel = 90;
    int octaveShift = 0;
    float rollPxPerSec = 120.0f;
    bool rollFollow = true;
    double rollStart = 0;
    float leftWidth = 400.0f, rollHeight = 230.0f;
    std::string status;
    std::string audioInfo;
    bool showHelp = false;
    bool flyMode = false;        // WASD free camera (the PC keyboard does not play notes meanwhile)
    float flySpeed = 1.5f;       // [m/s]
    bool showAbout = false;

    // settings & updates
    AppSettings settings;
    std::thread updThread;
    enum UpdState { UpdIdle, UpdChecking, UpdLatest, UpdAvailable, UpdDownloading, UpdError };
    std::atomic<int> updState{UpdIdle};
    std::atomic<float> updProgress{0};
    ReleaseInfo updInfo;
    std::string updErr;
    bool showUpdate = false;     // update window open
    bool updManual = false;      // started from the menu: also report "up to date" and errors
    void startUpdateCheck(bool manual);
    void startUpdateInstall();
    bool pcKeysDown[64] = {};
    float seekDrag = -1;

    // modes & presets
    bool simpleMode = true;
    float macros[phy::MacroCount] = {};
    phy::Params macroBase;
    std::string presetLabel = "コンサートグランド / ホール";
    std::vector<std::wstring> userPresets;  // file stems in presetDir()
    char presetName[96] = "";
    bool presetsScanned = false;
    std::wstring presetDir() const;
    void scanPresets();
    void applyLoadedParams(const phy::Params& p, const std::string& label);

    void loadMidi(const std::wstring& path);
    void loadDemo();
    void requestIR(double now);
    void pollIR(double now);
    void startExport();
    void shutdown();
};

// draws all UI; returns the 3D viewport rectangle in pixels
void drawUI(App& app, int winW, int winH, int& vx, int& vy, int& vw, int& vh);
void handlePcKeyboard(App& app);
