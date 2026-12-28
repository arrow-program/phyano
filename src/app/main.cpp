// Phyano - physically modelled piano player (Win32 + Direct3D 11 + Dear ImGui)
#include <windows.h>
#include <d3d11.h>
#include <dxgi.h>
#include <shellapi.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include "imgui.h"
#include "imgui_impl_dx11.h"
#include "imgui_impl_win32.h"

#include "../core/engine.h"
#include "audio_out.h"
#include "renderer3d.h"
#include "ui.h"
#include "../core/i18n.h"
using phy::tr;

static std::wstring wtr(const char* ja) {
    const char* u = tr(ja);
    int n = MultiByteToWideChar(CP_UTF8, 0, u, -1, nullptr, 0);
    std::wstring w(n > 0 ? n - 1 : 0, L' ');
    if (n > 1) MultiByteToWideChar(CP_UTF8, 0, u, -1, w.data(), n);
    return w;
}

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

static ID3D11Device* g_dev = nullptr;
static ID3D11DeviceContext* g_ctx = nullptr;
static IDXGISwapChain* g_sc = nullptr;
static ID3D11RenderTargetView* g_rtv = nullptr;
static UINT g_resizeW = 0, g_resizeH = 0;
static App* g_app = nullptr;

static void createRTV() {
    ID3D11Texture2D* bb = nullptr;
    g_sc->GetBuffer(0, IID_PPV_ARGS(&bb));
    g_dev->CreateRenderTargetView(bb, nullptr, &g_rtv);
    bb->Release();
}
static void releaseRTV() {
    if (g_rtv) { g_rtv->Release(); g_rtv = nullptr; }
}

static bool createDevice(HWND hwnd) {
    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 2;
    sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sd.BufferDesc.RefreshRate.Numerator = 60;
    sd.BufferDesc.RefreshRate.Denominator = 1;
    sd.Flags = DXGI_SWAP_CHAIN_FLAG_ALLOW_MODE_SWITCH;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    const D3D_FEATURE_LEVEL fl[] = {D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0};
    D3D_FEATURE_LEVEL got;
    HRESULT hr = D3D11CreateDeviceAndSwapChain(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, fl, 2, D3D11_SDK_VERSION, &sd, &g_sc,
                                               &g_dev, &got, &g_ctx);
    if (FAILED(hr)) return false;
    createRTV();
    return true;
}

static LRESULT WINAPI WndProc(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    if (ImGui_ImplWin32_WndProcHandler(hWnd, msg, wParam, lParam)) return true;
    switch (msg) {
        case WM_SIZE:
            if (wParam == SIZE_MINIMIZED) return 0;
            g_resizeW = (UINT)LOWORD(lParam);
            g_resizeH = (UINT)HIWORD(lParam);
            return 0;
        case WM_DROPFILES: {
            HDROP drop = (HDROP)wParam;
            wchar_t path[MAX_PATH];
            if (DragQueryFileW(drop, 0, path, MAX_PATH) && g_app) g_app->loadMidi(path);
            DragFinish(drop);
            return 0;
        }
        case WM_SYSCOMMAND:
            if ((wParam & 0xfff0) == SC_KEYMENU) return 0;
            break;
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProcW(hWnd, msg, wParam, lParam);
}

static void loadFonts(float scale) {
    ImGuiIO& io = ImGui::GetIO();
    static ImVector<ImWchar> ranges;
    ImFontGlyphRangesBuilder b;
    b.AddRanges(io.Fonts->GetGlyphRangesChineseFull());
    static const ImWchar extra[] = {0x2190, 0x21FF, 0x2200, 0x22FF, 0x2500, 0x25FF, 0x2600, 0x26FF, 0};
    b.AddRanges(extra);
    b.BuildRanges(&ranges);
    const wchar_t* candidates[] = {L"meiryo.ttc", L"YuGothM.ttc", L"msgothic.ttc"};
    wchar_t winDir[MAX_PATH];
    GetWindowsDirectoryW(winDir, MAX_PATH);
    ImFontConfig cfg;
    cfg.OversampleH = 1;
    cfg.OversampleV = 1;
    cfg.PixelSnapH = true;
    for (auto c : candidates) {
        std::wstring p = std::wstring(winDir) + L"\\Fonts\\" + c;
        if (GetFileAttributesW(p.c_str()) == INVALID_FILE_ATTRIBUTES) continue;
        char u8[MAX_PATH * 3];
        WideCharToMultiByte(CP_UTF8, 0, p.c_str(), -1, u8, sizeof(u8), nullptr, nullptr);
        if (io.Fonts->AddFontFromFileTTF(u8, 16.0f * scale, &cfg, ranges.Data)) return;
    }
    io.Fonts->AddFontDefault();
}

static void styleUI(float scale) {
    ImGui::StyleColorsDark();
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowRounding = 0;
    s.FrameRounding = 4;
    s.GrabRounding = 4;
    s.TabRounding = 4;
    s.FramePadding = ImVec2(6, 4);
    s.ItemSpacing = ImVec2(8, 5);
    ImVec4* c = s.Colors;
    c[ImGuiCol_WindowBg] = ImVec4(0.09f, 0.095f, 0.11f, 0.97f);
    c[ImGuiCol_FrameBg] = ImVec4(0.17f, 0.18f, 0.21f, 1);
    c[ImGuiCol_SliderGrab] = ImVec4(0.95f, 0.68f, 0.30f, 1);
    c[ImGuiCol_SliderGrabActive] = ImVec4(1.0f, 0.8f, 0.4f, 1);
    c[ImGuiCol_CheckMark] = ImVec4(1.0f, 0.75f, 0.35f, 1);
    c[ImGuiCol_Header] = ImVec4(0.35f, 0.27f, 0.17f, 1);
    c[ImGuiCol_HeaderHovered] = ImVec4(0.5f, 0.38f, 0.22f, 1);
    c[ImGuiCol_Button] = ImVec4(0.24f, 0.22f, 0.2f, 1);
    c[ImGuiCol_ButtonHovered] = ImVec4(0.45f, 0.35f, 0.2f, 1);
    c[ImGuiCol_Tab] = ImVec4(0.18f, 0.17f, 0.16f, 1);
    c[ImGuiCol_TabSelected] = ImVec4(0.48f, 0.34f, 0.18f, 1);
    c[ImGuiCol_TabHovered] = ImVec4(0.58f, 0.42f, 0.22f, 1);
    c[ImGuiCol_PlotHistogram] = ImVec4(0.95f, 0.6f, 0.25f, 1);
    s.ScaleAllSizes(scale);
}

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE, PWSTR cmdLine, int) {
    ImGui_ImplWin32_EnableDpiAwareness();
    AppSettings settings = loadSettings();
    phy::setLanguage(settings.lang >= 0 ? settings.lang : phy::systemLanguage());
    WNDCLASSEXW wc{sizeof(wc), CS_CLASSDC, WndProc, 0, 0, hInst, LoadIcon(nullptr, IDI_APPLICATION), LoadCursor(nullptr, IDC_ARROW),
                   nullptr, nullptr, L"PhyanoWnd", nullptr};
    RegisterClassExW(&wc);
    HWND hwnd = CreateWindowW(wc.lpszClassName, wtr("Phyano - 物理モデル・ピアノ").c_str(), WS_OVERLAPPEDWINDOW, 60, 40, 1600, 960, nullptr, nullptr,
                              hInst, nullptr);
    if (!createDevice(hwnd)) {
        MessageBoxW(hwnd, wtr("Direct3D 11 の初期化に失敗しました").c_str(), L"Phyano", MB_ICONERROR);
        return 1;
    }
    DragAcceptFiles(hwnd, TRUE);
    ShowWindow(hwnd, SW_SHOWMAXIMIZED);
    UpdateWindow(hwnd);

    float dpi = ImGui_ImplWin32_GetDpiScaleForHwnd(hwnd);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags &= ~ImGuiConfigFlags_NavEnableKeyboard;  // keys are used to play the piano
    styleUI(dpi);
    loadFonts(dpi);
    ImGui_ImplWin32_Init(hwnd);
    ImGui_ImplDX11_Init(g_dev, g_ctx);

    Renderer3D r3d;
    if (!r3d.init(g_dev, g_ctx)) {
        MessageBoxW(hwnd, wtr("シェーダの初期化に失敗しました").c_str(), L"Phyano", MB_ICONERROR);
        return 1;
    }
    RECT rc;
    GetClientRect(hwnd, &rc);
    r3d.resize(rc.right - rc.left, rc.bottom - rc.top);

    phy::Engine engine(48000, 256, 0, true);
    App app;
    g_app = &app;
    app.engine = &engine;
    app.renderer = &r3d;
    app.hwnd = hwnd;
    app.settings = settings;
    if (settings.checkUpdates) app.startUpdateCheck(false);
    app.leftWidth = 410 * dpi;
    app.rollHeight = 240 * dpi;
    engine.setParams(app.params);
    app.lastSent = app.params;
    app.irParams = app.params;
    app.irParams.room.W = -1;  // force initial IR computation
    r3d.focusPiano(app.params, 0);
    // command line: [file.mid] [--play] [--cam N] [--slow X]
    //   [--export-video out.mp4 [--vstart S] [--vend S] [--vres 0-3] [--vfps N]]: write a video and exit
    bool autoPlay = false;
    std::wstring videoOut;
    {
        int argc = 0;
        LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
        bool loaded = false;
        for (int i = 1; i < argc; ++i) {
            std::wstring a = argv[i];
            if (a == L"--play") autoPlay = true;
            else if (a == L"--cam" && i + 1 < argc) r3d.focusPiano(app.params, _wtoi(argv[++i]));
            else if (a == L"--view" && i + 6 < argc) {  // yaw pitch dist x y z (relative to the piano)
                float v[6];
                for (float& q : v) q = (float)_wtof(argv[++i]);
                const phy::Placement pl = phy::placementFrom(app.params.room);
                r3d.cam.yaw = pl.yaw + v[0]; r3d.cam.pitch = v[1]; r3d.cam.dist = v[2];
                r3d.cam.target = pl.toWorld({v[3], v[4], v[5]});
            }
            else if (a == L"--slow" && i + 1 < argc) app.params.out.simSpeed = (float)_wtof(argv[++i]);
            else if (a == L"--upright") app.params.ham.pianoType = phy::PianoUpright;
            else if (a == L"--nolid") app.scene.showLid = false;
            else if (a == L"--detail") app.simpleMode = false;
            else if (a == L"--export-video" && i + 1 < argc) videoOut = argv[++i];
            else if (a == L"--vstart" && i + 1 < argc) app.videoStart = (float)_wtof(argv[++i]);
            else if (a == L"--vend" && i + 1 < argc) app.videoEnd = (float)_wtof(argv[++i]);
            else if (a == L"--vres" && i + 1 < argc) app.videoRes = _wtoi(argv[++i]);
            else if (a == L"--vfps" && i + 1 < argc) app.videoFps = _wtoi(argv[++i]);
            else if (a.size() > 4 && a[0] != L'-') { app.loadMidi(a); loaded = true; }
        }
        LocalFree(argv);
        if (!loaded) app.loadDemo();
    }
    (void)cmdLine;
    if (!videoOut.empty()) {
        // headless video export (used for testing): same job the Export tab builds, run to the end
        app.videoPath = videoOut;
        app.startVideoExport();
        if (app.videoThread.joinable()) app.videoThread.join();
        const int exitCode = app.videoSt && app.videoSt->ok ? 0 : 1;
        if (app.videoSt) {
            FILE* f = _wfopen((videoOut + L".log").c_str(), L"wb");
            if (f) { fprintf(f, "%s\n", app.videoSt->message.c_str()); fclose(f); }
        }
        app.shutdown();
        ImGui_ImplDX11_Shutdown();
        ImGui_ImplWin32_Shutdown();
        ImGui::DestroyContext();
        DestroyWindow(hwnd);
        return exitCode;
    }

    AudioOut audio;
    std::string err;
    if (audio.start(48000, [&](float* buf, int n) { engine.renderRealtime(buf, n); }, err)) {
        char b[256];
        snprintf(b, sizeof(b), tr("出力: %s (バッファ %.0f ms)"), audio.deviceName().c_str(), audio.latencyMs());
        app.audioInfo = b;
    } else {
        app.audioInfo = tr("オーディオ出力エラー: ") + err;
        app.status = app.audioInfo;
    }

    if (autoPlay) engine.play();
    auto t0 = std::chrono::steady_clock::now();
    bool orbiting = false, panning = false;
    int key3d = -1;
    bool done = false;
    while (!done) {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
            if (msg.message == WM_QUIT) done = true;
        }
        if (done) break;
        if (g_resizeW != 0 && g_resizeH != 0) {
            releaseRTV();
            g_sc->ResizeBuffers(0, g_resizeW, g_resizeH, DXGI_FORMAT_UNKNOWN, 0);
            createRTV();
            r3d.resize((int)g_resizeW, (int)g_resizeH);
            g_resizeW = g_resizeH = 0;
        }
        double now = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        app.haveFrame = engine.getFrame(engine.heardSample(), app.frame);

        ImGui_ImplDX11_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();
        handlePcKeyboard(app);
        GetClientRect(hwnd, &rc);
        int W = rc.right - rc.left, H = rc.bottom - rc.top;
        int vx = 0, vy = 0, vw = W, vh = H;
        drawUI(app, W, H, vx, vy, vw, vh);

        // 3D viewport mouse handling
        ImVec2 mp = io.MousePos;
        bool inView = mp.x >= vx && mp.y >= vy && mp.x < vx + vw && mp.y < vy + vh && !io.WantCaptureMouse;
        app.scene.highlightKey = -1;
        if (inView) {
            int hk = r3d.pickKey(mp.x - vx, mp.y - vy, vw, vh, app.params);
            app.scene.highlightKey = hk;
            if (io.MouseWheel != 0 && app.flyMode) app.flySpeed = std::clamp(app.flySpeed * (io.MouseWheel > 0 ? 1.2f : 1.0f / 1.2f), 0.05f, 20.0f);
            else if (io.MouseWheel != 0) r3d.cam.dist = std::clamp(r3d.cam.dist * (io.MouseWheel > 0 ? 0.88f : 1.0f / 0.88f), 0.15f, 80.0f);
            if (ImGui::IsMouseClicked(0)) {
                if (hk >= 0) {
                    key3d = hk;
                    engine.liveNote(hk, app.liveVel);
                    app.selectedKey = hk;
                } else {
                    orbiting = true;
                }
            }
            if (ImGui::IsMouseClicked(1) || ImGui::IsMouseClicked(2)) panning = true;
        }
        if (app.flyMode) {
            // free camera: the orbit camera's eye moves, its target stays at the same distance in front of it
            Camera& c = r3d.cam;
            auto back = [&] { return phy::Vec3{std::cos(c.pitch) * std::sin(c.yaw), std::sin(c.pitch), std::cos(c.pitch) * std::cos(c.yaw)}; };
            phy::Vec3 eye = c.target + back() * c.dist;
            if ((orbiting && ImGui::IsMouseDown(0)) || (panning && (ImGui::IsMouseDown(1) || ImGui::IsMouseDown(2)))) {
                c.yaw += io.MouseDelta.x * 0.004f;
                c.pitch = std::clamp(c.pitch + io.MouseDelta.y * 0.004f, -1.5f, 1.5f);
            } else {
                orbiting = panning = false;
            }
            if (!io.WantTextInput && !io.KeyCtrl) {
                auto held = [](ImGuiKey k) { return ImGui::IsKeyDown(k) ? 1.0f : 0.0f; };
                phy::Vec3 right = {-std::cos(c.yaw), 0, std::sin(c.yaw)};  // left-handed view (see computeViewProj)
                phy::Vec3 mv = back() * (held(ImGuiKey_S) - held(ImGuiKey_W)) + right * (held(ImGuiKey_D) - held(ImGuiKey_A)) +
                               phy::Vec3{0, held(ImGuiKey_E) - held(ImGuiKey_Q), 0};
                float len = std::sqrt(mv.x * mv.x + mv.y * mv.y + mv.z * mv.z);
                if (len > 1e-3f) eye = eye + mv * (app.flySpeed * (io.KeyShift ? 4.0f : 1.0f) * std::min(io.DeltaTime, 0.1f) / len);
            }
            c.target = eye - back() * c.dist;
        } else if (orbiting && ImGui::IsMouseDown(0)) {
            r3d.cam.yaw += io.MouseDelta.x * 0.006f;
            r3d.cam.pitch = std::clamp(r3d.cam.pitch + io.MouseDelta.y * 0.005f, -0.2f, 1.55f);
        } else {
            orbiting = false;
        }
        if (app.flyMode) {
        } else if (panning && (ImGui::IsMouseDown(1) || ImGui::IsMouseDown(2))) {
            float cy = std::cos(r3d.cam.yaw), sy = std::sin(r3d.cam.yaw);
            phy::Vec3 right = {cy, 0, -sy};
            float k = r3d.cam.dist * 0.0015f;
            r3d.cam.target = r3d.cam.target - right * (io.MouseDelta.x * k) + phy::Vec3{0, io.MouseDelta.y * k, 0};
        } else {
            panning = false;
        }
        if (key3d >= 0 && !ImGui::IsMouseDown(0)) {
            engine.liveNote(key3d, 0);
            key3d = -1;
        }

        // push parameter changes
        const phy::Params& p = app.params;
        const phy::Params& q = app.lastSent;
        if (!(p.str == q.str) || !(p.ham == q.ham) || !(p.dmp == q.dmp) || !(p.sb == q.sb) || !(p.room == q.room) ||
            !(p.mics == q.mics) || !(p.out == q.out)) {
            engine.setParams(app.params);
            app.lastSent = app.params;
        }
        app.pollIR(now);
        app.pollVoicing(now);

        ImGui::Render();
        const float clear[4] = {0.05f, 0.055f, 0.07f, 1.0f};
        g_ctx->OMSetRenderTargets(1, &g_rtv, nullptr);
        g_ctx->ClearRenderTargetView(g_rtv, clear);
        app.scene.p = &app.params;
        app.scene.f = app.haveFrame ? &app.frame : nullptr;
        r3d.render(g_rtv, vx, vy, vw, vh, app.scene);
        D3D11_VIEWPORT full{0, 0, (float)W, (float)H, 0, 1};
        g_ctx->RSSetViewports(1, &full);
        g_ctx->OMSetRenderTargets(1, &g_rtv, nullptr);
        ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        // vsync; when minimised/occluded Present returns at once, so don't spin the GPU
        // (an uncapped loop makes graphics cards whine and wastes the CPU the audio needs)
        HRESULT pr = g_sc->Present(1, 0);
        if (pr == DXGI_STATUS_OCCLUDED || IsIconic(hwnd)) Sleep(30);
        else if (GetForegroundWindow() != hwnd) Sleep(8);
    }
    audio.stop();
    app.shutdown();
    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    releaseRTV();
    if (g_sc) g_sc->Release();
    if (g_ctx) g_ctx->Release();
    if (g_dev) g_dev->Release();
    DestroyWindow(hwnd);
    UnregisterClassW(wc.lpszClassName, wc.hInstance);
    return 0;
}
