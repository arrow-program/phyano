// Command line front-end: offline rendering and self tests.
//   phyano_cli render <in.mid|--demo> <out.wav> [--gpu] [--points N] [--fs 48000] [--tempo 1.0]
//   phyano_cli test
#include <windows.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "../core/engine.h"
#include "../core/fft.h"
#include "../core/midi_file.h"
#include "../core/offline.h"
#include "../core/preset_io.h"
#include "../core/preset_io.h"
#include "../core/room.h"
#include "../core/soundboard.h"
#include "../core/string_fd.h"
#include "../core/voicing.h"
#include <algorithm>

using namespace phy;

static std::string narrow(const std::wstring& w) {
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr, nullptr);
    std::string s(n, 0);
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, s.data(), n, nullptr, nullptr);
    if (!s.empty() && s.back() == 0) s.pop_back();
    return s;
}

// estimate fundamental of a signal by FFT peak + parabolic interpolation in a range
static double estimateF0(const std::vector<float>& x, int fs, double fGuess) {
    int n = nextPow2((int)x.size());
    n = std::min(n, 1 << 20);
    RealFFT fft(n);
    std::vector<float> buf(n, 0.0f), re(n / 2 + 1), im(n / 2 + 1);
    for (size_t i = 0; i < x.size() && (int)i < n; ++i) {
        double w = 0.5 - 0.5 * std::cos(2 * 3.14159265 * i / (x.size() - 1));
        buf[i] = (float)(x[i] * w);
    }
    fft.forward(buf.data(), re.data(), im.data());
    int lo = std::max(1, (int)(fGuess * 0.9 * n / fs)), hi = std::min(n / 2 - 1, (int)(fGuess * 1.1 * n / fs) + 1);
    int best = lo;
    double bm = 0;
    for (int k = lo; k <= hi; ++k) {
        double m = re[k] * re[k] + im[k] * im[k];
        if (m > bm) { bm = m; best = k; }
    }
    auto mag = [&](int k) { return std::log(std::sqrt((double)re[k] * re[k] + (double)im[k] * im[k]) + 1e-30); };
    double a = mag(best - 1), b = mag(best), c = mag(best + 1);
    double d = 0.5 * (a - c) / (a - 2 * b + c);
    return (best + d) * fs / n;
}

static int selfTest() {
    Params p;
    const int fs = 48000;
    printf("key  target_f0   fd_N os   measured   cents   B        T60\n");
    int bad = 0;
    for (int key : {0, 12, 27, 39, 48, 60, 72, 80, 87}) {
        KeyPhysics kp = computeKeyPhysics(key, p);
        FitInput in{kp.f0[0], kp.B, kp.L, kp.T, kp.mu, kp.t60, 1.0f, kp.alpha, kp.hammerWidth,
                    kp.hammerM, kp.hammerK, kp.hammerP, kp.hammerAlpha, (float)fs, p.str.maxPoints};
        FDCoeffs c;
        if (!fitFDString(in, c)) { printf("%3d fit failed\n", key); ++bad; continue; }
        FDString s;
        s.init(c);
        s.strike(hammerSpeed(80, p.ham));
        std::vector<float> out(fs * 4, 0.0f);  // long enough to resolve 27 Hz to a few cents
        int contactEnd = -1;
        for (int t = 0; t < (int)out.size(); t += 16) {
            s.process(out.data() + t, 16, nullptr, 0, 0);
            if (contactEnd < 0 && !s.hammerActive()) contactEnd = t;
        }
        printf("     fitF0=%.3f contact=%.2fms ", c.fitF0, contactEnd * 1000.0 / fs);
        float pk = 0;
        for (float v : out) pk = std::max(pk, std::fabs(v));
        double f = estimateF0(out, fs, kp.f0[0]);
        double cents = 1200 * std::log2(f / kp.f0[0]);
        printf("%3d  %9.3f  %5d %2d  %9.3f  %6.2f  %.2e  %5.2f  peakF=%.3fN valid=%d\n", key, kp.f0[0], c.N, c.os, f, cents,
               kp.B, kp.t60, pk, s.valid());
        if (std::fabs(cents) > 5 || !s.valid() || !(pk > 0)) ++bad;
    }
    // room
    auto t0 = std::chrono::steady_clock::now();
    auto ir = computeRoomIR(p, fs);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    printf("room IR: len=%d (%.2fs) images=%d tmix=%.3fs %.0fms  RT60:", ir->len, ir->len / (double)fs, ir->images,
           ir->tMix, ms);
    for (int b = 0; b < kNumBands; ++b) printf(" %.2f", ir->rt60[b]);
    printf("\n direct delay L=%.2fms R=%.2fms\n", ir->directDelayMs[0], ir->directDelayMs[1]);
    // engine speed test: demo song realtime factor
    Engine eng(fs, 256, 0, false);
    eng.setParams(p);
    eng.setKernel(MatrixConvolver::makeKernel(*ir, 256));
    eng.setSong(makeDemoSong());
    eng.play();
    std::vector<float> l(256), r(256);
    auto t1 = std::chrono::steady_clock::now();
    int blocks = fs * 6 / 256;
    float pk = 0;
    for (int i = 0; i < blocks; ++i) {
        eng.processBlock(l.data(), r.data());
        for (int t = 0; t < 256; ++t) pk = std::max(pk, std::max(std::fabs(l[t]), std::fabs(r[t])));
    }
    double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
    auto st = eng.stats();
    printf("engine: 6s demo rendered in %.2fs (%.1fx realtime), peak=%.3f, strings=%d, modes=%d f1=%.1fHz\n", el, 6.0 / el, pk,
           st.activeStrings, st.modes, st.lowestMode);
    printf("%s\n", bad ? "SELFTEST: FAIL" : "SELFTEST: OK");
    return bad ? 1 : 0;
}

int wmain(int argc, wchar_t** argv) {
    SetConsoleOutputCP(CP_UTF8);
    if (argc >= 2 && std::wstring(argv[1]) == L"test") return selfTest();
    if (argc >= 3 && std::wstring(argv[1]) == L"sbdump") {
        // impulse response of the soundboard: unit force at segment 5 -> zone sum, raw float32 file
        Params p;
        for (int i = 3; i + 1 < argc; i += 2)
            if (std::wstring(argv[i]) == L"--set") {
                std::string kv(argv[i + 1], argv[i + 1] + wcslen(argv[i + 1]));
                paramsFromText(kv, p);
            }
        Soundboard sb;
        sb.build(p.sb, p.ham, 48000.0f);
        const int B = 512, nb = 94;
        std::vector<float> seg((size_t)kBridgeSegs * B), zones((size_t)kNumZones * B), out;
        for (int b = 0; b < nb; ++b) {
            std::fill(seg.begin(), seg.end(), 0.0f);
            if (b == 0) seg[(size_t)(_wgetenv(L"PHYANO_SEG") ? _wtoi(_wgetenv(L"PHYANO_SEG")) : 5) * B] = 1.0f;
            sb.process(seg.data(), B, B, zones.data(), nullptr, nullptr, nullptr);
            for (int t = 0; t < B; ++t) {
                float s = 0;
                for (int z = 0; z < kNumZones; ++z) s += zones[(size_t)z * B + t];
                out.push_back(s);
            }
        }
        const auto& mf = sb.modeFreqs();
        printf("modes %zu  top %.0f Hz  coincidence %.0f Hz\n", mf.size(), mf.empty() ? 0.0f : mf.back(), sb.coincidence());
        FILE* f = _wfopen(argv[2], L"wb");
        if (f) { fwrite(out.data(), sizeof(float), out.size(), f); fclose(f); }
        return 0;
    }
    if (argc >= 5 && std::wstring(argv[1]) == L"forcedump") {
        // forcedump OUT key v [--set k=v]: hammer force and bridge output of one string, float32 pairs, 0.5 s
        Params p;
        for (int i = 5; i + 1 < argc; i += 2)
            if (std::wstring(argv[i]) == L"--set") {
                std::string kv(argv[i + 1], argv[i + 1] + wcslen(argv[i + 1]));
                paramsFromText(kv, p);
            }
        KeyPhysics kp = computeKeyPhysics(_wtoi(argv[3]), p);
        FitInput in{kp.f0[0], kp.B, kp.L, kp.T, kp.mu, kp.t60, p.str.hfDamp, kp.alpha, kp.hammerWidth,
                    kp.hammerM, kp.hammerK, kp.hammerP, kp.hammerAlpha, 48000.0f, std::max(8, p.str.maxPoints), kp.lossLin};
        FDCoeffs c;
        if (!fitFDString(in, c)) return 1;
        FDString s;
        s.init(c);
        s.strike((float)_wtof(argv[4]));
        std::vector<float> o;
        for (int t = 0; t < 24000; ++t) {
            float out[1] = {0};
            s.process(out, 1, nullptr, 0, 1);
            o.push_back(s.hammerForce());
            o.push_back(out[0]);
        }
        FILE* f = _wfopen(argv[2], L"wb");
        if (f) { fwrite(o.data(), sizeof(float), o.size(), f); fclose(f); }
        printf("N %d alpha %.3f\n", c.N, kp.alpha);
        return 0;
    }
    if (argc >= 2 && std::wstring(argv[1]) == L"contact") {
        // hammer contact duration / peak force of a single string (key, hammer speed sweep)
        Params p;
        for (int i = 2; i + 1 < argc; i += 2)
            if (std::wstring(argv[i]) == L"--set") {
                std::string kv(argv[i + 1], argv[i + 1] + wcslen(argv[i + 1]));
                paramsFromText(kv, p);
            }
        for (int key : {15, 27, 39, 51, 63, 75}) {
            KeyPhysics kp = computeKeyPhysics(key, p);
            FitInput in{kp.f0[0], kp.B, kp.L, kp.T, kp.mu, kp.t60, p.str.hfDamp, kp.alpha, kp.hammerWidth,
                        kp.hammerM, kp.hammerK, kp.hammerP, kp.hammerAlpha, 48000.0f, std::max(8, p.str.maxPoints), kp.lossLin};
            FDCoeffs c;
            if (!fitFDString(in, c)) continue;
            printf("key %2d f0 %6.1f M %.2fg alpha %.3f :", key, kp.f0[0], kp.hammerM * 1e3f, kp.alpha);
            for (float v : {0.8f, 2.0f, 4.5f}) {
                FDString s;
                s.init(c);
                s.strike(v);
                float out[1], fmax = 0;
                int t = 0, first = -1, last = -1;
                for (; t < 4800; ++t) {
                    out[0] = 0;
                    s.process(out, 1, nullptr, 0, 1);
                    float F = s.hammerForce();
                    if (F > 0) { if (first < 0) first = t; last = t; }
                    fmax = std::max(fmax, F);
                    if (!s.hammerActive() && t > 10) break;
                }
                printf("  v%.1f: %.2f ms %.0f N", v, (last - first + 1) / 48.0f, fmax);
            }
            printf("\n");
        }
        return 0;
    }
    if (argc >= 2 && std::wstring(argv[1]) == L"fitdump") {
        Params p;
        for (int key = 0; key < kNumKeys; key += (key < 66 ? 6 : 1)) {
            KeyPhysics kp = computeKeyPhysics(key, p);
            FitInput in{kp.f0[0], kp.B, kp.L, kp.T, kp.mu, kp.t60, p.str.hfDamp, kp.alpha, kp.hammerWidth,
                        kp.hammerM / std::max(1, kp.nStrings), kp.hammerK / std::max(1, kp.nStrings), kp.hammerP,
                        kp.hammerAlpha, 48000.0f, std::max(8, p.str.maxPoints), kp.lossLin};
            FDCoeffs c;
            bool ok = fitFDString(in, c);
            printf("key %2d f0 %7.1f L %.3f ok %d N %3d os %d fit %7.1f lam2 %.3f mu2 %.4f s0 %.2f s1c %.4f "
                   "alpha*N %.2f h0 %d hc %d M %.2fg\n",
                   key, kp.f0[0], kp.L, ok, c.N, c.os, c.fitF0, c.lam2, c.mu2, c.sigma0, c.s1c, kp.alpha * c.N,
                   c.hStart, c.hCount, kp.hammerM * 1e3f);
        }
        return 0;
    }
    if (argc >= 2 && std::wstring(argv[1]) == L"retunetest") {
        // a held, ringing note; string parameters change while it sounds
        Engine eng(48000, 256, 0, false);
        Params p;
        p.out.roomMix = 0;
        p.out.limiter = false;
        eng.setParams(p);
        std::vector<float> L(256), R(256), all;
        auto run = [&](double sec) { for (int b = 0; b < (int)(sec * 48000 / 256); ++b) { eng.processBlock(L.data(), R.data()); all.insert(all.end(), L.begin(), L.end()); } };
        eng.liveNote(27, 100);  // C3, held
        run(1.0);
        size_t mark = all.size();
        auto rms = [&](size_t a, size_t b) { double s = 0; for (size_t i = a; i < b; ++i) s += (double)all[i] * all[i]; return std::sqrt(s / std::max<size_t>(1, b - a)); };
        // fundamental: strongest DFT bin between 100 and 200 Hz (C3 = 131 Hz, +1 semitone = 139 Hz)
        auto zc = [&](size_t a, size_t b) {
            double best = 0, bf = 0;
            for (double f = 100; f < 200; f += 0.25) {
                double re = 0, im = 0, w = 2 * 3.14159265358979 * f / 48000.0;
                for (size_t i = a; i < b; ++i) { re += all[i] * std::cos(w * i); im += all[i] * std::sin(w * i); }
                if (re * re + im * im > best) { best = re * re + im * im; bf = f; }
            }
            return bf;
        };
        double r0 = rms(mark - 4800, mark), f0 = zc(mark - 24000, mark);
        Params q = p;
        q.str.a4Hz = 466.16f;     // +1 semitone
        q.str.t60Scale = 0.15f;   // much shorter decay
        q.str.maxPoints = 128;    // different grid -> state is resampled
        eng.setParams(q);
        run(1.0);
        double r1 = rms(all.size() - 4800, all.size()), f1 = zc(all.size() - 24000, all.size());
        float maxStep = 0, maxStepBefore = 0;
        for (size_t i = mark - 2000; i < mark + 2000 && i < all.size(); ++i) maxStep = std::max(maxStep, std::fabs(all[i] - all[i - 1]));
        for (size_t i = mark - 24000; i < mark - 2000; ++i) maxStepBefore = std::max(maxStepBefore, std::fabs(all[i] - all[i - 1]));
        bool finite = true;
        for (float v : all) finite &= std::isfinite(v);
        printf("before: rms %.3g, fundamental %.1f Hz\nafter:  rms %.3g (%.1f dB), fundamental %.1f Hz (ratio %.4f, expect 1.0595)\n",
               r0, f0, r1, 20 * std::log10(r1 / r0), f1, f1 / f0);
        if (argc >= 3) {
            std::vector<float> st(all.size() * 2);
            for (size_t i = 0; i < all.size(); ++i) st[i * 2] = st[i * 2 + 1] = all[i];
            writeWav(argv[2], st.data(), all.size(), 48000, 32, false);
        }
        printf("largest sample step around the change %.3g vs before %.3g, finite %d\n", maxStep, maxStepBefore, finite);
        return 0;
    }
    if (argc >= 2 && std::wstring(argv[1]) == L"presettest") {
        int bad = 0;
        for (auto& bp : builtinPresets()) {
            Params a;
            bp.apply(a);
            Params b;  // start from defaults, read everything back
            paramsFromText(paramsToText(a), b);
            bool same = paramsToText(a) == paramsToText(b);
            float m[MacroCount] = {};
            Params c = applyMacros(a, m);
            bool idem = paramsToText(c) == paramsToText(a);
            for (int i = 0; i < MacroCount; ++i) m[i] = (i % 2) ? 1.0f : -1.0f;
            Params d = applyMacros(a, m);
            bool inRoom = true;
            for (auto& mc : d.mics) inRoom &= mc.x > 0 && mc.x < d.room.W && mc.z > 0 && mc.z < d.room.D && mc.y > 0 && mc.y < d.room.H;
            inRoom &= d.room.pianoX > 0 && d.room.pianoX < d.room.W && d.room.pianoZ > 0 && d.room.pianoZ < d.room.D;
            printf("%-40s roundtrip %s  macros0 %s  extremes-in-room %s\n", bp.name, same ? "OK" : "NG", idem ? "OK" : "NG", inRoom ? "OK" : "NG");
            bad += !same + !idem + !inRoom;
        }
        return bad ? 1 : 0;
    }
    if (argc >= 3 && std::wstring(argv[1]) == L"convtest") {
        // feed a sine into zone 2 only; out: ch0 = convolver mic0, ch1 = the IR zone2->mic0 (for a reference convolution)
        Params p;
        auto ir = computeRoomIR(p, 48000);
        const int B = 512;
        MatrixConvolver cv;
        cv.init(B);
        cv.setKernel(MatrixConvolver::makeKernel(*ir, B));
        const int blocks = 48000 * 4 / B;
        std::vector<float> in((size_t)kNumZones * B), out((size_t)kNumMics * B), x((size_t)blocks * B * 2);
        for (int b = 0; b < blocks; ++b) {
            std::fill(in.begin(), in.end(), 0.0f);
            for (int t = 0; t < B; ++t) {
                double n = (double)b * B + t;
                in[(size_t)2 * B + t] = (float)(30.0 * std::sin(2 * 3.14159265358979 * 1047.0 * n / 48000.0));
            }
            cv.process(in.data(), out.data(), nullptr);
            for (int t = 0; t < B; ++t) {
                size_t n = (size_t)b * B + t;
                x[n * 2] = out[t];
                x[n * 2 + 1] = n < ir->ir[2][0].size() ? ir->ir[2][0][n] : 0.0f;
            }
        }
        writeWav(argv[2], x.data(), (size_t)blocks * B, 48000, 32, false);
        printf("convtest written\n");
        return 0;
    }
    if (argc >= 3 && std::wstring(argv[1]) == L"ir") {
        Params p;
        auto ir = computeRoomIR(p, 48000);
        std::vector<float> x((size_t)ir->len * 2);
        for (int i = 0; i < ir->len; ++i) {
            for (int z = 0; z < kNumZones; ++z) { x[i * 2] += ir->ir[z][0][i]; x[i * 2 + 1] += ir->ir[z][1][i]; }
        }
        writeWav(argv[2], x.data(), ir->len, 48000, 32, false);
        printf("ir written, len %d\n", ir->len);
        return 0;
    }
    if (argc < 4 || std::wstring(argv[1]) != L"render") {
        printf("usage:\n  phyano_cli render <in.mid|--demo> <out.wav> [--gpu] [--points N] [--fs 48000] [--tempo 1]\n"
               "  phyano_cli test\n");
        return 2;
    }
    RenderJob job;
    std::wstring in = argv[2];
    job.outPath = argv[3];
    for (int i = 4; i < argc; ++i) {
        std::wstring a = argv[i];
        if (a == L"--gpu") job.useGpu = true;
        else if (a == L"--points" && i + 1 < argc) job.params.str.maxPoints = _wtoi(argv[++i]);
        else if (a == L"--fs" && i + 1 < argc) job.sampleRate = _wtoi(argv[++i]);
        else if (a == L"--tempo" && i + 1 < argc) job.params.out.tempo = (float)_wtof(argv[++i]);
        else if (a == L"--seconds" && i + 1 < argc) job.tailSec = _wtof(argv[++i]);
        else if (a == L"--dry") job.params.out.roomMix = 0.0f;
        else if (a == L"--rt") job.realtimePath = true;
        else if (a == L"--set" && i + 1 < argc) {
            // --set key=value  (same keys as a preset file, e.g. str.unisonCoupling=0)
            std::wstring kv = argv[++i];
            std::string line(kv.begin(), kv.end());
            paramsFromText(line, job.params);
        }
        else if (a == L"--zones" && i + 1 < argc) job.zonesPath = argv[++i];
        else if (a == L"--upright") job.params.ham.pianoType = PianoUpright;
        else if (a == L"--preset" && i + 1 < argc) {
            std::string e2;
            if (!loadPreset(argv[++i], job.params, e2)) { printf("preset error: %s\n", e2.c_str()); return 1; }
        }
        else if (a == L"--nolimit") job.params.out.limiter = false;
        else if (a == L"--rawlevel") job.normalize = false, job.bits = 32;
        else if (a == L"--hf" && i + 1 < argc) job.params.sb.hfDirect = (float)_wtof(argv[++i]);
    }
    std::string err;
    if (in == L"--demo") job.song = makeDemoSong();
    else job.song = loadMidiFile(in, err);
    if (!job.song) { printf("MIDI error: %s\n", err.c_str()); return 1; }
    printf("song: %s, %zu notes, %.1fs\n", job.song->name.c_str(), job.song->notes.size(), job.song->length);
    if (job.params.voice.enabled && job.params.voice.autoVoice && !job.params.voice.valid) {
        auto tv = std::chrono::steady_clock::now();
        VoicingResult vr;
        if (computeVoicing(job.params, vr)) {
            job.params.voice.gainDb = vr.gainDb;
            job.params.voice.valid = true;
            job.params.voice.scaleRev = kScaleRev;
            printf("voicing: %.1fs, correction %+.1f .. %+.1f dB\n",
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - tv).count(),
                   *std::min_element(vr.gainDb.begin(), vr.gainDb.end()), *std::max_element(vr.gainDb.begin(), vr.gainDb.end()));
            if (getenv("PHYANO_VOICEDUMP"))
                for (int k = 0; k < kNumKeys; ++k)
                    printf("  key %2d  measured %+6.1f  gain %+6.1f\n", k, vr.measuredDb[k], vr.gainDb[k]);
        }
    }
    RenderStatus st;
    std::thread th([&] { renderSong(job, st); });
    int lastPct = -1;
    while (!st.done) {
        int pct = (int)(st.progress * 100);
        if (pct / 10 != lastPct / 10) {
            printf("  %3d%%  %.2fx\n", pct, st.speedX.load());
            fflush(stdout);
            lastPct = pct;
        }
        Sleep(100);
    }
    th.join();
    printf("%s\n", st.message.c_str());
    return st.ok ? 0 : 1;
}

