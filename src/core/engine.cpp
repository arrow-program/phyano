#include "engine.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace phy {

static constexpr int kMaxFramesPerBlock = 64;

Engine::Engine(int fs, int blockSize, int threads, bool realtime)
    : fs_(fs), B_(std::clamp(nextPow2(blockSize), 64, kMaxBlock)), realtime_(realtime) {
    pool_ = std::make_unique<ThreadPool>(threads);
    notes_.resize(kNumKeys);
    for (int i = 0; i < kNumKeys; ++i) notes_[i].key = i;
    seg_.assign((size_t)kBridgeSegs * B_, 0.0f);
    zones_.assign((size_t)kNumZones * B_, 0.0f);
    dispPrev_.assign((size_t)kBridgeSegs * B_, 0.0f);
    dispNext_.assign((size_t)kBridgeSegs * B_, 0.0f);
    mics_.assign((size_t)kNumMics * B_, 0.0f);
    conv_.init(B_);
    if (realtime_) {
        staging_.resize(kMaxFramesPerBlock);
        frames_.resize(720);
        ringSize_ = B_ * 16;
        ring_.assign((size_t)ringSize_ * 2, 0.0f);
    }
    keyPhysShadow_.resize(kNumKeys);
    keyCoeffShadow_.resize(kNumKeys);
    applyParams(Params(), true);
}

Engine::~Engine() = default;

// ------------------------------------------------------------------ commands
void Engine::push(Cmd c) {
    std::lock_guard<std::mutex> lk(cmdMtx_);
    if (c.type == 4) songShadow_ = c.song;
    cmds_.push_back(std::move(c));
}
void Engine::setParams(const Params& p) { Cmd c{7}; c.params = std::make_shared<Params>(p); push(c); }
void Engine::setSong(std::shared_ptr<Song> s) { Cmd c{4}; c.song = s; push(c); }
void Engine::play() { push(Cmd{0}); }
void Engine::pause() { push(Cmd{1}); }
void Engine::stop() { push(Cmd{2}); }
void Engine::seek(double t) { Cmd c{3}; c.t = t; push(c); }
void Engine::liveNote(int key, int vel) { Cmd c{5}; c.a = key; c.b = vel; push(c); }
void Engine::livePedal(int cc, int v) { Cmd c{6}; c.a = cc; c.b = v; push(c); }
void Engine::setKernel(std::shared_ptr<MatrixConvolver::Kernel> k) { Cmd c{8}; c.kernel = k; push(c); }

std::shared_ptr<Song> Engine::song() const {
    std::lock_guard<std::mutex> lk(cmdMtx_);
    return songShadow_;
}

EngineStats Engine::stats() const {
    std::lock_guard<std::mutex> lk(statMtx_);
    return stats_;
}

std::vector<FDCoeffs> Engine::keyCoeffs(int key) const {
    std::lock_guard<std::mutex> lk(keyMtx_);
    return keyCoeffShadow_[std::clamp(key, 0, kNumKeys - 1)];
}
KeyPhysics Engine::keyPhysics(int key) const {
    std::lock_guard<std::mutex> lk(keyMtx_);
    return keyPhysShadow_[std::clamp(key, 0, kNumKeys - 1)];
}

double Engine::songTimeOfSample(int64_t s) const {
    if (!playing_.load()) return songOffset_;
    return songOffset_ + (double)(s - songOrigin_) / fs_ * tempo_;
}
int64_t Engine::sampleOfSongTime(double t) const {
    return songOrigin_ + (int64_t)std::llround((t - songOffset_) / tempo_ * fs_);
}

void Engine::rebuildNote(NoteVoice& n, bool keepState) {
    n.kp = computeKeyPhysics(n.key, P_);
    int maxN = P_.str.maxPoints;
    if (backend_) maxN = std::min(maxN, kGpuMaxPoints);
    const int oldN = n.nStr;
    n.nStr = 0;
    // Part of the string loss is moved out of the string (sigma0) into a resistive bridge shared by the unison
    // strings. One string alone decays as before; together, the in-phase mode loses energy N times faster
    // (prompt sound) and the out-of-phase modes keep ringing (aftersound) -> double decay & beating.
    // (Not on the GPU kernel, which has no per-sample bridge coupling.)
    const float share = backend_ ? 0.0f : std::clamp(P_.str.unisonCoupling * n.kp.unisonShare, 0.0f, 0.95f);
    const bool pol2 = !backend_ && P_.str.twoPolarizations;
    float sigmaBridge = 0;
    // one hammer strikes all unison strings in parallel: each string carries 1/n of its mass and felt
    // stiffness (giving every string the whole hammer makes it too heavy against the string impedance:
    // contact far too long, treble fundamentals almost not excited at mp and a 20 dB jump at mf)
    const float hamShare = std::pow((float)std::max(1, n.kp.nStrings), -P_.ham.unisonShare);
    // the bridge spring lowers the in-phase mode by about nStrings * kBridgeReact and leaves the out-of-phase
    // modes alone: tune the strings up by half of that, so attack and aftersound sit either side of the pitch
    const float reactTune = (share > 0 && n.kp.nStrings > 1) ? 1.0f + 0.5f * kBridgeReact * n.kp.nStrings : 1.0f;
    for (int i = 0; i < n.kp.nStrings; ++i) {
        FitInput in{n.kp.f0[i] * reactTune, n.kp.B, n.kp.L, n.kp.T, n.kp.mu, n.kp.t60, P_.str.hfDamp,
                    n.kp.alpha, n.kp.hammerWidth, n.kp.hammerM * hamShare, n.kp.hammerK * hamShare, n.kp.hammerP,
                    n.kp.hammerAlpha,
                    (float)fs_, std::max(8, maxN), n.kp.lossLin,
                    n.kp.hasDamper ? n.kp.damperPos : 0.0f, n.kp.damperWidth};
        FDCoeffs c;
        if (!fitFDString(in, c)) continue;
        if (n.nStr == 0) sigmaBridge = share * c.sigma0;
        c.sigma0 *= (1.0f - share);
        n.coeffs[n.nStr] = c;
        // live parameter change on a ringing string: keep its vibration, swap the physics underneath
        if (keepState && n.nStr < oldN) n.str[n.nStr].retune(c);
        else n.str[n.nStr].init(c);
        if (pol2) {
            // horizontal polarisation: same string, slightly different effective tuning (bridge reactance),
            // coarser grid (it carries the low, long-ringing partials of the aftersound)
            FitInput ih = in;
            ih.f0 *= std::pow(2.0f, kPolDetuneCents / 1200.0f);
            ih.maxN = std::max(8, maxN / 2);
            FDCoeffs ch;
            if (!fitFDString(ih, ch)) ch = c;
            ch.sigma0 *= (1.0f - share);
            n.coeffsH[n.nStr] = ch;
            if (keepState && n.nStr < oldN && n.pol2) n.strH[n.nStr].retune(ch);
            else n.strH[n.nStr].init(ch);
        }
        ++n.nStr;
    }
    if (!keepState || !pol2) n.bridgeY = 0;
    n.pol2 = pol2;
    // string end at a resistance R: mode decay sigma = 2 f0 Zs / R  (Zs = sqrt(T mu))
    const float Zs = std::sqrt(n.kp.T * n.kp.mu);
    n.bridgeInvR = (sigmaBridge > 0 && n.nStr > 0) ? sigmaBridge / (2.0f * n.kp.f0[0] * Zs) : 0.0f;
    if (!keepState) n.bridgeX = 0;
    n.bridgeC = (n.bridgeInvR > 0 && n.nStr > 1) ? kBridgeReact * n.kp.L / n.kp.T : 0.0f;
    // 2x2 bridge admittance [[Gv, Gc], [Gc, Gh]] (positive definite: Gc^2 < Gv Gh)
    {
        const float c = std::clamp(P_.str.polCoupling, 0.0f, 0.95f);
        n.gH = n.bridgeInvR * kPolHorizAdmit;
        n.gC = c * std::sqrt(n.bridgeInvR * n.gH);
        // vertical bridge velocity = Gv Fv + Gc Fh: the horizontal force reaches the board with weight Gc / Gv
        n.polOut = n.bridgeInvR > 0 ? n.gC / n.bridgeInvR : c * std::sqrt(kPolHorizAdmit);
    }
    // longitudinal modes of the string: f_k = k c_L / 2L, c_L = sqrt(EA / mu)
    {
        const float pi = 3.14159265f;
        const float EA = 2.0e11f * pi * n.kp.coreD * n.kp.coreD * 0.25f;
        n.longK = EA / (2.0f * n.kp.T * n.kp.T);
        const float cL = std::sqrt(EA / n.kp.mu);
        const float t60L = 0.35f;  // longitudinal modes are strongly damped
        const float r = std::exp(-6.9078f / (t60L * fs_));
        n.nLong = 0;
        for (int k = 1; k <= NoteVoice::kLongModes; ++k) {
            float f = k * cL / (2.0f * n.kp.L);
            if (f > 0.42f * fs_) break;
            float w = 2 * pi * f / fs_;
            float a1 = 2 * r * std::cos(w), a2 = -r * r;
            // normalise the resonator  y = a1 y1 + a2 y2 + x  to unit gain at its peak
            float re = 1 - a1 * std::cos(w) - a2 * std::cos(2 * w), im = a1 * std::sin(w) + a2 * std::sin(2 * w);
            float g = std::sqrt(re * re + im * im);
            int j = n.nLong++;
            n.lA1[j] = a1;
            n.lA2[j] = a2;
            n.lG[j] = g * 3.0f / k;  // peak gain 3/k relative to the direct path
            if (!keepState) n.lY1[j] = n.lY2[j] = 0;
        }
    }
    keyBridgeSeg(n.key, n.seg0, n.segW);
    n.needsRebuild = false;
}

void Engine::applyParams(const Params& p, bool force) {
    bool strCh = force || !(p.str == P_.str) || !(p.ham == P_.ham);
    bool dmpCh = force || !(p.dmp == P_.dmp);
    bool sbCh = force || !(p.sb == P_.sb) || p.ham.strikePos != P_.ham.strikePos || p.ham.pianoType != P_.ham.pianoType;
    if (!force && p.out.tempo != P_.out.tempo) {
        double now = songTimeOfSample(sim_);
        songOffset_ = now;
        songOrigin_ = sim_;
        tempo_ = std::clamp(p.out.tempo, 0.05f, 4.0f);
    }
    if (force) tempo_ = std::clamp(p.out.tempo, 0.05f, 4.0f);
    P_ = p;
    if (strCh || dmpCh) {
        for (auto& n : notes_) {
            if (strCh) {
                if (!n.simActive || !backend_) rebuildNote(n, n.simActive);
                else {
                    n.needsRebuild = true;
                    n.kp = computeKeyPhysics(n.key, P_);  // damper data etc. live
                }
            } else {
                KeyPhysics k = computeKeyPhysics(n.key, P_);
                n.kp.damperT60 = k.damperT60;
                n.kp.hasDamper = k.hasDamper;
            }
        }
        if (strCh && backend_) backend_->rebuild(notes_);
        std::lock_guard<std::mutex> lk(keyMtx_);
        for (int i = 0; i < kNumKeys; ++i) {
            keyPhysShadow_[i] = notes_[i].kp;
            keyCoeffShadow_[i].assign(notes_[i].coeffs, notes_[i].coeffs + notes_[i].nStr);
        }
    }
    for (auto& n : notes_)
        n.voiceGain = (P_.voice.enabled && P_.voice.valid) ? std::pow(10.0f, P_.voice.gainDb[n.key] / 20.0f) : 1.0f;
    if (force || p.ham.pianoType != mechType_) {
        mech_.build(P_, (float)fs_);
        mechType_ = P_.ham.pianoType;
    }
    if (sbCh) {
        sb_.build(P_.sb, P_.ham, (float)fs_);
        std::fill(dispPrev_.begin(), dispPrev_.end(), 0.0f);
    }
    float flight = P_.ham.flightMM * 1e-3f;
    for (auto& n : notes_)
        if (n.hState == HRest) n.hPos = -flight;
}

void Engine::resetAll() {
    mech_.reset();
    float flight = P_.ham.flightMM * 1e-3f;
    for (auto& n : notes_) {
        for (int i = 0; i < n.nStr; ++i) n.str[i].reset();
        for (int i = 0; i < n.nStr; ++i) n.strH[i].reset();
        n.bridgeX = n.bridgeY = 0;
        if (backend_) backend_->resetNote(n);
        if (n.needsRebuild) rebuildNote(n);
        n.simActive = false;
        n.keyDown = false;
        n.held = 0;
        n.sostHeld = false;
        n.hState = HRest;
        n.hPos = -flight;
        n.hVel = 0;
        n.keyVis = 0;
        n.contactSample = -1;
        n.peak = 0;
        n.level = 0;
        n.quiet = 0;
    }
    pending_.clear();
}

void Engine::doSeek(double t) {
    resetAll();
    if (!song_) return;
    t = std::clamp(t, 0.0, song_->length);
    const auto& N = song_->notes;
    noteIdx_ = std::lower_bound(N.begin(), N.end(), t, [](const SongNote& a, double v) { return a.t0 < v; }) - N.begin();
    offIdx_ = 0;
    while (offIdx_ < offOrder_.size() && N[offOrder_[offIdx_]].t1 < t) ++offIdx_;
    // skip note-offs of notes that started before t (they are not sounding)
    sustainVal_ = sostVal_ = softVal_ = 0;
    ctrlIdx_ = 0;
    for (; ctrlIdx_ < song_->ctrls.size() && song_->ctrls[ctrlIdx_].t < t; ++ctrlIdx_) {
        const auto& c = song_->ctrls[ctrlIdx_];
        if (c.cc == 64) sustainVal_ = c.value;
        if (c.cc == 66) sostVal_ = c.value;
        if (c.cc == 67) softVal_ = c.value;
    }
    songOffset_ = t;
    songOrigin_ = sim_;
    updateDampers(0);
    for (auto& n : notes_) { n.curDamp = n.damperFactor; n.nev = 0; }
}

void Engine::handleCommands() {
    {
        std::unique_lock<std::mutex> lk(cmdMtx_, std::defer_lock);
        if (realtime_) {
            if (!lk.try_lock()) return;
        } else {
            lk.lock();
        }
        cmdsLocal_.swap(cmds_);
    }
    for (auto& c : cmdsLocal_) {
        switch (c.type) {
            case 0:
                if (song_ && !playing_) {
                    double now = songOffset_;
                    if (now >= song_->length) { doSeek(0); now = 0; }
                    songOffset_ = now;
                    songOrigin_ = sim_;
                    playing_ = true;
                }
                break;
            case 1:
                if (playing_) {
                    songOffset_ = songTimeOfSample(sim_);
                    playing_ = false;
                    for (auto& n : notes_) n.held = 0, n.keyDown = false;
                    pending_.clear();
                    // continue the sequencer from here on resume
                    if (song_) {
                        double t = songOffset_;
                        const auto& N = song_->notes;
                        noteIdx_ = std::lower_bound(N.begin(), N.end(), t, [](const SongNote& a, double v) { return a.t0 < v; }) - N.begin();
                        offIdx_ = 0;
                        while (offIdx_ < offOrder_.size() && N[offOrder_[offIdx_]].t1 < t) ++offIdx_;
                    }
                    updateDampers(0);
                }
                break;
            case 2:
                playing_ = false;
                doSeek(0);
                break;
            case 3: {
                bool was = playing_;
                playing_ = false;
                doSeek(c.t);
                playing_ = was;
                break;
            }
            case 4:
                song_ = c.song;
                offOrder_.clear();
                if (song_) {
                    offOrder_.resize(song_->notes.size());
                    for (size_t i = 0; i < offOrder_.size(); ++i) offOrder_[i] = (int)i;
                    std::sort(offOrder_.begin(), offOrder_.end(),
                              [&](int a, int b) { return song_->notes[a].t1 < song_->notes[b].t1; });
                }
                playing_ = false;
                doSeek(0);
                break;
            case 5:
            case 6:
                break;  // handled in block timeline (see processBlock)
            case 7:
                applyParams(*c.params, false);
                break;
            case 8:
                conv_.setKernel(c.kernel);
                hasKernel_ = conv_.hasKernel();
                break;
        }
    }
    // keep live events for the timeline
    std::vector<Cmd> live;
    for (auto& c : cmdsLocal_)
        if (c.type == 5 || c.type == 6) live.push_back(c);
    cmdsLocal_.clear();
    cmdsLocal_.swap(live);
}

float Engine::pedalDamp() const {
    float s = sustainVal_ / 127.0f;
    return std::clamp(1.0f - (s - 0.3f) / 0.4f, 0.0f, 1.0f);
}

void Engine::updateDampers(int off) {
    float pd = pedalDamp();
    for (auto& n : notes_) {
        float f = n.kp.hasDamper ? ((n.keyDown || n.sostHeld) ? 0.0f : pd) : 0.0f;
        if (f != n.damperFactor) {
            n.damperFactor = f;
            if (n.nev < 48) n.ev[n.nev++] = {off, 1, f, 0};
            else n.ev[47] = {off, 1, f, 0};
        }
    }
}

void Engine::keyDownAt(int key, int vel, int64_t contact, int64_t launch) {
    NoteVoice& n = notes_[key];
    n.held++;
    n.keyDown = true;
    n.launchPos = n.hState == HContact ? 0.0f : n.hPos;
    n.hState = HFlight;
    n.launchSample = launch;
    n.contactSample = std::max(contact, launch + 1);
    n.strikeV = hammerSpeed(vel, P_.ham);
    n.strikeSoft = softVal_ >= 64 ? 1 : 0;
    if (n.needsRebuild && !n.simActive) rebuildNote(n);
    n.simActive = true;
    n.quiet = 0;
}

void Engine::keyUp(int key) {
    NoteVoice& n = notes_[key];
    n.held = std::max(0, n.held - 1);
    if (n.held == 0) n.keyDown = false;
}

// ------------------------------------------------------------------ mechanics
static inline bool hamActiveOf(const NoteVoice& n, int i, bool gpu) { return gpu ? n.gHam[i] : n.str[i].hammerActive(); }
static inline float hamEtaOf(const NoteVoice& n, int i, bool gpu) { return gpu ? n.gEta[i] : n.str[i].hammerEta(); }
static inline float hamVelOf(const NoteVoice& n, int i, bool gpu) { return gpu ? n.gVel[i] : n.str[i].hammerVel(); }

void Engine::advanceMechanics(NoteVoice& n, int from, int to) {
    const bool gpu = backend_ != nullptr;
    const float flight = P_.ham.flightMM * 1e-3f;
    const float check = P_.ham.checkMM * 1e-3f;
    const int64_t tEnd = sim_ + to;
    float dt = (float)(to - from) / fs_;
    switch (n.hState) {
        case HFlight: {
            double span = (double)(n.contactSample - n.launchSample);
            float fr = (float)std::clamp((tEnd - n.launchSample) / std::max(1.0, span), 0.0, 1.0);
            n.hPos = n.launchPos + (0.0f - n.launchPos) * fr;
            n.keyVis = std::max(n.keyVis, fr);
            break;
        }
        case HContact: {
            int first = -1;
            bool any = false;
            for (int i = 0; i < n.nStr; ++i)
                if (n.struck[i]) {
                    if (first < 0) first = i;
                    if (hamActiveOf(n, i, gpu)) any = true;
                }
            if (first < 0) { n.hState = HFree; n.hVel = -0.5f; break; }
            n.hPos = hamEtaOf(n, first, gpu);
            if (!any) {
                n.hState = HFree;
                n.hVel = std::min(-0.05f, hamVelOf(n, first, gpu));
            }
            break;
        }
        case HFree: {
            float rem = dt;
            while (rem > 0 && n.hState == HFree) {
                float h = std::min(rem, 0.0005f);
                rem -= h;
                n.hVel -= 9.81f * h;
                n.hPos += n.hVel * h;
                if (n.keyDown && n.hPos <= -check && n.hVel < 0) {
                    n.hState = HCaught;
                    n.hPos = -check;
                    n.hVel = 0;
                } else if (n.hPos <= -flight) {
                    n.hState = HRest;
                    n.hPos = -flight;
                    n.hVel = 0;
                }
            }
            break;
        }
        case HCaught:
            if (!n.keyDown) { n.hState = HFree; n.hVel = 0; }
            break;
        default:
            n.hPos = -flight;
            break;
    }
    if (n.hState != HFlight) {
        float target = n.keyDown ? 1.0f : 0.0f;
        if (n.keyVis > target) n.keyVis = std::max(target, n.keyVis - dt / 0.035f);
        else if (n.keyVis < target) n.keyVis = std::min(target, n.keyVis + dt / 0.02f);
    }
    float lift = n.kp.hasDamper ? 1.0f - n.curDamp : 0.0f;
    float rate = dt / std::max(0.005f, P_.dmp.rampMs * 1e-3f);
    if (n.damperVis < lift) n.damperVis = std::min(lift, n.damperVis + rate);
    else n.damperVis = std::max(lift, n.damperVis - rate);
}

void Engine::captureSnap(NoteVoice& n, int fi) {
    VisualFrame& f = staging_[fi];
    int k = n.key;
    f.key[k] = n.keyVis;
    f.hammer[k] = n.hPos;
    f.damper[k] = n.damperVis;
    f.level[k] = n.level;
    if (n.simActive && n.nStr > 0 && !backend_) n.str[0].snapshot(f.str[k], kSnapPts);
    else std::memset(f.str[k], 0, sizeof(f.str[k]));
}

void Engine::processNoteCPU(NoteVoice& n, int B, const float* bridgeDisp, float coupling, float rampCoef) {
    std::memset(n.out, 0, sizeof(float) * B);
    // sort events by offset
    std::stable_sort(n.ev, n.ev + n.nev, [](const NoteEvent& a, const NoteEvent& b) { return a.off < b.off; });
    float sigmaD = 6.9078f / std::max(0.02f, n.kp.damperT60);
    float bd[kMaxBlock];
    int ei = 0;
    size_t si = 0;
    int pos = 0;
    for (;;) {
        while (ei < n.nev && n.ev[ei].off <= pos) {
            const NoteEvent& e = n.ev[ei++];
            if (e.type == 0) {
                n.hState = HContact;
                bool soft = e.soft && n.nStr >= 2;
                for (int i = 0; i < n.nStr; ++i) {
                    n.struck[i] = !(soft && i == 0);
                    if (n.struck[i]) {
                        n.str[i].strike(e.v, 1.0f, soft || e.soft ? 0.75f : 1.0f);
                        if (n.pol2) n.strH[i].strike(e.v * P_.str.polHammer, 1.0f, soft || e.soft ? 0.75f : 1.0f);
                    }
                }
                n.simActive = true;
            } else {
                if (e.v < 0.5f)  // the damper is taken off before it has settled (fast repetition, quick pedalling)
                    for (int i = 0; i < n.nStr; ++i) n.str[i].damperLift();
                if (n.simActive && e.v >= 0.5f && n.curDamp < 0.5f && n.kp.hasDamper && P_.ham.releaseNoise > 0) {
                    // the damper heads fall back onto the strings (one head on all unison strings)
                    // treble damper heads are much smaller and lighter than the bass ones
                    const float share = (1.0f - 0.7f * std::min(1.0f, n.key / 68.0f)) / std::max(1, n.nStr);
                    const float vd = kDamperDropV * std::sqrt(P_.ham.releaseNoise);
                    for (int i = 0; i < n.nStr; ++i)
                        n.str[i].damperDrop(vd, kDamperMass * share, kDamperFeltK * share, 2.5f, 3.0f);
                }
                n.curDamp = e.v;
            }
        }
        while (si < snapOffs_.size() && snapOffs_[si] <= pos) captureSnap(n, (int)si++);
        if (pos >= B) break;
        int next = B;
        if (ei < n.nev) next = std::min(next, n.ev[ei].off);
        if (si < snapOffs_.size()) next = std::min(next, snapOffs_[si]);
        if (next <= pos) next = pos + 1;
        int len = next - pos;
        if (n.simActive && n.nStr > 0) {
            const float* bptr = nullptr;
            if (coupling > 0 && !n.source) {
                const float* d0 = bridgeDisp + (size_t)n.seg0 * B + pos;
                const float* d1 = bridgeDisp + (size_t)(n.seg0 + 1) * B + pos;
                for (int t = 0; t < len; ++t) bd[t] = coupling * (d0[t] * (1 - n.segW) + d1[t] * n.segW);
                bptr = bd;
            }
            float dampT = n.curDamp * sigmaD;
            const float gLong = P_.str.longitudinal * kLongBridgeMix;
            if (n.bridgeInvR > 0 || gLong > 0 || n.pol2) {
                // sample-by-sample so the unison strings see each other through the shared bridge
                const float leak = 2.0f * 3.14159265f * 15.0f / fs_;  // bridge spring below ~15 Hz (no drift)
                const float invFs = 1.0f / fs_;
                const float hpA = 1.0f - 2.0f * 3.14159265f * 25.0f / fs_;
                for (int t = 0; t < len; ++t) {
                    float b = n.bridgeX + (bptr ? bptr[t] : 0.0f);
                    float fsum = 0, fsq = 0, hsum = 0, fs1[kMaxStrings];
                    for (int i = 0; i < n.nStr; ++i) {
                        float f = 0;
                        n.str[i].process(&f, 1, &b, dampT, rampCoef);
                        fs1[i] = f;
                        fsum += f;
                    }
                    if (n.bridgeC > 0) {
                        // bridge spring, solved implicitly: x = C * sum F(x), F linear in the end position
                        float a = 0;
                        for (int i = 0; i < n.nStr; ++i) a += n.str[i].endCoef();
                        const float x = n.bridgeC * fsum / (1.0f + n.bridgeC * a);
                        fsum = 0;
                        for (int i = 0; i < n.nStr; ++i) {
                            fs1[i] += n.str[i].moveEnd(x);
                            fsum += fs1[i];
                        }
                    }
                    for (int i = 0; i < n.nStr; ++i) fsq += fs1[i] * fs1[i];
                    if (n.pol2) {
                        float bh = n.bridgeY;
                        for (int i = 0; i < n.nStr; ++i) {
                            float f = 0;
                            n.strH[i].process(&f, 1, &bh, dampT * kDampHoriz, rampCoef);
                            hsum += f;
                            fsq += f * f;  // tension modulation sees both polarisations
                        }
                        n.bridgeY += (n.gC * fsum + n.gH * hsum) * invFs - n.bridgeY * leak;
                    }
                    n.bridgeX += (n.bridgeInvR * fsum + n.gC * hsum) * invFs - n.bridgeX * leak;
                    float o = fsum + n.polOut * hsum;
                    if (gLong > 0) {
                        // tension modulation (EA/2) u_x^2 = longK * F_T^2, DC removed, + longitudinal resonances
                        float x = n.longK * fsq;
                        float hp = hpA * (n.lHp + x - n.lHpX);
                        n.lHpX = x;
                        n.lHp = hp;
                        float y = hp;
                        for (int k = 0; k < n.nLong; ++k) {
                            float v = n.lA1[k] * n.lY1[k] + n.lA2[k] * n.lY2[k] + hp;
                            n.lY2[k] = n.lY1[k];
                            n.lY1[k] = v;
                            y += v * n.lG[k];
                        }
                        o += gLong * y;
                    }
                    n.out[pos + t] += o;
                }
            } else {
                for (int i = 0; i < n.nStr; ++i) n.str[i].process(n.out + pos, len, bptr, dampT, rampCoef);
            }
        }
        advanceMechanics(n, pos, next);
        pos = next;
    }
}


void Engine::processBlock(float* outL, float* outR) {
    auto tStart = std::chrono::steady_clock::now();
    handleCommands();
    const int B = B_;
    const int64_t bs = sim_, be = sim_ + B;
    for (auto& n : notes_) n.nev = 0;

    // ---------------- timeline of key / pedal events in this block
    struct TL { int off; int kind; int key; int a; int64_t contact, launch; };
    TL tl[512];
    int ntl = 0;
    auto addTL = [&](TL t) { if (ntl < 512) tl[ntl++] = t; };
    const float flight = P_.ham.flightMM * 1e-3f;
    for (auto& c : cmdsLocal_) {
        if (c.type == 5) {
            int key = std::clamp(c.a, 0, kNumKeys - 1);
            if (c.b > 0) {
                float v = hammerSpeed(c.b, P_.ham);
                int64_t fl = (int64_t)(flight / v * fs_);
                addTL({0, 0, key, c.b, bs + fl, bs});
            } else {
                addTL({0, 1, key, 0, 0, 0});
            }
        } else if (c.type == 6) {
            addTL({0, 2, c.a, c.b, 0, 0});
        }
    }
    cmdsLocal_.clear();
    if (playing_ && song_) {
        const auto& N = song_->notes;
        const double maxFl = flight / std::max(0.05f, P_.ham.vMin) + 0.01;
        const int64_t maxFlS = (int64_t)(maxFl * fs_);
        while (noteIdx_ < N.size() && sampleOfSongTime(N[noteIdx_].t0) - maxFlS < be) {
            const SongNote& sn = N[noteIdx_++];
            int64_t contact = sampleOfSongTime(sn.t0);
            float v = hammerSpeed(sn.vel, P_.ham);
            int64_t launch = contact - (int64_t)(flight / v * fs_);
            pending_.push_back({sn.key, sn.vel, launch, contact});
        }
        for (size_t i = 0; i < pending_.size();) {
            if (pending_[i].launch < be) {
                auto& p = pending_[i];
                addTL({(int)std::clamp<int64_t>(p.launch - bs, 0, B - 1), 0, p.key, p.vel, std::max(p.contact, bs), p.launch});
                pending_.erase(pending_.begin() + i);
            } else {
                ++i;
            }
        }
        while (offIdx_ < offOrder_.size() && sampleOfSongTime(N[offOrder_[offIdx_]].t1) < be) {
            const SongNote& sn = N[offOrder_[offIdx_++]];
            addTL({(int)std::clamp<int64_t>(sampleOfSongTime(sn.t1) - bs, 0, B - 1), 1, sn.key, 0, 0, 0});
        }
        const auto& C = song_->ctrls;
        while (ctrlIdx_ < C.size() && sampleOfSongTime(C[ctrlIdx_].t) < be) {
            const SongCtrl& c = C[ctrlIdx_++];
            addTL({(int)std::clamp<int64_t>(sampleOfSongTime(c.t) - bs, 0, B - 1), 2, c.cc, c.value, 0, 0});
        }
        if (songTimeOfSample(bs) > song_->length + 0.5 && pending_.empty()) {
            songOffset_ = song_->length;
            playing_ = false;
        }
    }
    std::stable_sort(tl, tl + ntl, [](const TL& a, const TL& b) { return a.off < b.off; });
    for (int i = 0; i < ntl; ++i) {
        const TL& e = tl[i];
        if (e.kind == 0) keyDownAt(e.key, e.a, e.contact, e.launch);
        else if (e.kind == 1) {
            const bool wasDown = notes_[e.key].keyDown;
            keyUp(e.key);
            if (wasDown && !notes_[e.key].keyDown)
                mech_.impact(MechKeyRelease, e.key / (float)(kNumKeys - 1), e.off, 0.15f, P_.ham.releaseNoise);  // key lifted by its return spring, rail felt
        } else {
            const float pn = P_.dmp.pedalNoise * kPedalLevel;
            if (e.key == 64) {
                // the pedal lever bottoms on its felt / is thrown back against its stop (the dampers' own landing
                // on the strings is simulated in the strings)
                if (e.a >= 64 && sustainVal_ < 64) mech_.impact(MechPedalDown, 0.6f, e.off, 0.3f, pn);
                if (e.a < 64 && sustainVal_ >= 64) mech_.impact(MechPedalUp, 0.6f, e.off, 0.35f, pn);
            }
            if (e.key == 67 && (e.a >= 64) != (softVal_ >= 64))
                mech_.impact(MechKeyframe, 1.0f, e.off, 0.05f, pn);  // the action slides against its stop
            if (e.key == 66 && (e.a >= 64) != (sostVal_ >= 64))
                mech_.impact(MechPedalDown, 0.4f, e.off, 0.2f, pn);
            if (e.key == 64) sustainVal_ = e.a;
            if (e.key == 66) {
                if (e.a >= 64 && sostVal_ < 64)
                    for (auto& n : notes_) n.sostHeld = n.keyDown;
                if (e.a < 64)
                    for (auto& n : notes_) n.sostHeld = false;
                sostVal_ = e.a;
            }
            if (e.key == 67) softVal_ = e.a;
        }
        updateDampers(e.off);
    }
    // contact events for hammers in flight
    for (auto& n : notes_) {
        if (n.hState == HFlight && n.contactSample < be) {
            int off = (int)std::clamp<int64_t>(n.contactSample - bs, 0, B - 1);
            if (n.nev < 48) n.ev[n.nev++] = {off, 0, n.strikeV, n.strikeSoft};
        }
    }
    const float coupling = P_.str.bridgeCoupling;
    const bool symp = P_.str.sympathetic && coupling > 0 && pedalDamp() < 0.5f;
    if (symp)
        for (auto& n : notes_)
            if (n.damperFactor < 0.5f && n.nStr > 0) {
                if (n.needsRebuild && !n.simActive) rebuildNote(n);
                n.simActive = true;
            }

    // ---------------- visual snapshot offsets
    snapOffs_.clear();
    if (realtime_) {
        int interval = std::max(1, (int)(P_.out.simSpeed * fs_ / 120.0f));
        while ((be - nextSnap_) / interval >= kMaxFramesPerBlock) interval *= 2;
        if (nextSnap_ < bs) nextSnap_ = bs;
        while (nextSnap_ < be) {
            snapOffs_.push_back((int)(nextSnap_ - bs));
            nextSnap_ += interval;
        }
    }

    // ---------------- active list
    act_.clear();
    for (auto& n : notes_) {
        float lift = n.kp.hasDamper ? 1.0f - n.damperFactor : 0.0f;
        bool anim = n.keyVis > 0.0005f || n.keyDown || std::fabs(n.damperVis - lift) > 1e-4f || n.hState != HRest;
        if (n.simActive || n.nev > 0 || anim) act_.push_back(&n);
        else {
            n.curDamp = n.damperFactor;
            for (size_t i = 0; i < snapOffs_.size(); ++i) captureSnap(n, (int)i);
        }
    }
    std::sort(act_.begin(), act_.end(), [](NoteVoice* a, NoteVoice* b) {
        long long ca = 0, cb = 0;
        if (a->simActive) for (int i = 0; i < a->nStr; ++i) ca += (long long)a->coeffs[i].N * a->coeffs[i].os;
        if (b->simActive) for (int i = 0; i < b->nStr; ++i) cb += (long long)b->coeffs[i].N * b->coeffs[i].os;
        return ca > cb;
    });
    const float rampCoef = 1.0f - std::exp(-1.0f / (std::max(1.0f, P_.dmp.rampMs) * 1e-3f * fs_));

    for (auto* n : act_) {
        for (int i = 0; i < n->nev; ++i)
            if (n->ev[i].type == 0) {
                n->source = true;
                // the key lands on the keybed about when the hammer meets the string; key speed ~ hammer / 5
                mech_.impact(MechKeyBottom, n->key / (float)(kNumKeys - 1), n->ev[i].off, n->ev[i].v / 5.0f,
                             P_.ham.actionNoise * kActionLevel);
            }
        if (n->damperFactor >= 0.5f && !n->keyDown) n->source = false;
    }

    // ---------------- strings
    if (backend_) {
        std::vector<NoteVoice*> sim;
        for (auto* n : act_) {
            std::stable_sort(n->ev, n->ev + n->nev, [](const NoteEvent& a, const NoteEvent& b) { return a.off < b.off; });
            for (int i = 0; i < n->nev; ++i)
                if (n->ev[i].type == 0) {
                    bool soft = n->ev[i].soft && n->nStr >= 2;
                    for (int s = 0; s < n->nStr; ++s) n->struck[s] = !(soft && s == 0);
                    n->hState = HContact;
                }
            if (n->simActive) sim.push_back(n);
            else std::memset(n->out, 0, sizeof(float) * B);
        }
        backend_->process(sim, B, dispPrev_.data(), coupling, rampCoef);
        for (auto* n : act_) {
            for (int i = 0; i < n->nev; ++i)
                if (n->ev[i].type == 1) n->curDamp = n->ev[i].v;
            advanceMechanics(*n, 0, B);
        }
    } else {
        pool_->parallelFor((int)act_.size(), [&](int i) {
            processNoteCPU(*act_[i], B, dispPrev_.data(), coupling, rampCoef);
        });
    }

    // ---------------- post: levels, deactivation, bridge accumulation
    std::fill(seg_.begin(), seg_.end(), 0.0f);
    if (segSrc_.size() != seg_.size()) segSrc_.assign(seg_.size(), 0.0f);
    std::fill(segSrc_.begin(), segSrc_.end(), 0.0f);
    int activeNotes = 0, activeStrings = 0;
    long long grid = 0;
    for (auto* n : act_) {
        if (symp && coupling > 0 && n->simActive && !n->source) {
            // a string whose bridge end is moved quasi-statically pushes back with T/L * b. That is just the
            // board's extra stiffness, not sound; radiating it (times the voicing gain) only loops the board
            // motion back. Keep the resonant reaction only.
            float kq = 0;
            for (int i = 0; i < n->nStr; ++i) kq += n->coeffs[i].outCoef / std::max(1, n->coeffs[i].N);
            kq *= coupling;
            const float* d0 = &dispPrev_[(size_t)n->seg0 * B];
            const float* d1 = &dispPrev_[(size_t)(n->seg0 + 1) * B];
            for (int t = 0; t < B; ++t) n->out[t] += kq * (d0[t] * (1 - n->segW) + d1[t] * n->segW);
        }
        float pk = 0;
        for (int t = 0; t < B; ++t) pk = std::max(pk, std::fabs(n->out[t]));
        n->peak = pk;
        n->level = std::max(pk, n->level * 0.93f);
        if (n->simActive) {
            ++activeNotes;
            activeStrings += n->nStr;
            for (int i = 0; i < n->nStr; ++i) grid += (long long)n->coeffs[i].N * n->coeffs[i].os;
            float* s0 = &seg_[(size_t)n->seg0 * B];
            float* s1 = &seg_[(size_t)(n->seg0 + 1) * B];
            float w1 = n->segW * n->voiceGain, w0 = (1 - n->segW) * n->voiceGain;
            for (int t = 0; t < B; ++t) {
                s0[t] += n->out[t] * w0;
                s1[t] += n->out[t] * w1;
            }
            if (symp && n->source) {
                // physical force (no voicing gain) of the struck strings
                float* r0 = &segSrc_[(size_t)n->seg0 * B];
                float* r1 = &segSrc_[(size_t)(n->seg0 + 1) * B];
                for (int t = 0; t < B; ++t) {
                    float f = n->out[t];
                    r0[t] += f * (1 - n->segW);
                    r1[t] += f * n->segW;
                }
            }
            if (pk < 3e-6f && n->hState != HFlight && n->hState != HContact) {
                if (++n->quiet > 8 && !(symp && n->damperFactor < 0.5f)) {
                    n->simActive = false;
                    for (int i = 0; i < n->nStr; ++i) n->str[i].reset();
                    for (int i = 0; i < n->nStr; ++i) n->strH[i].reset();
                    n->bridgeX = n->bridgeY = 0;
                    n->source = false;
                    n->lHp = n->lHpX = 0;
                    for (int k = 0; k < NoteVoice::kLongModes; ++k) n->lY1[k] = n->lY2[k] = 0;
                    if (backend_) backend_->resetNote(*n);
                    if (n->needsRebuild) rebuildNote(*n);
                    n->level = 0;
                }
            } else {
                n->quiet = 0;
            }
        }
    }

    mech_.process(B, B, seg_.data(), symp ? segSrc_.data() : nullptr);

    // ---------------- soundboard
    segDbg_.assign(seg_.begin(), seg_.end());  // debug: bridge forces before the soundboard
    sb_.process(seg_.data(), B, B, zones_.data(), dispNext_.data(), symp ? segSrc_.data() : nullptr, pool_.get());
    if (!symp) std::fill(dispNext_.begin(), dispNext_.end(), 0.0f);
    std::swap(dispPrev_, dispNext_);

    // ---------------- room
    if (hasKernel_) conv_.process(zones_.data(), mics_.data(), pool_.get());
    else std::fill(mics_.begin(), mics_.end(), 0.0f);
    const float panL[kNumZones] = {0.9f, 0.7f, 0.45f, 0.25f};
    const float panR[kNumZones] = {0.25f, 0.45f, 0.7f, 0.9f};
    const float mix = hasKernel_ ? std::clamp(P_.out.roomMix, 0.0f, 1.0f) : 0.0f;
    const float g = std::pow(10.0f, P_.out.gainDb / 20.0f) / std::max(1e-4f, P_.out.fullScalePa);
    float pkL = 0, pkR = 0;
    const float limAtt = 1.0f - std::exp(-5.0f / kLimLook);
    const float limRel = 1.0f - std::exp(-1.0f / (0.15f * fs_));
    for (int t = 0; t < B; ++t) {
        float dl = 0, dr = 0;
        for (int z = 0; z < kNumZones; ++z) {
            float v = zones_[(size_t)z * B + t] / 3.0f;  // dry: pressure at 3 m
            dl += v * panL[z];
            dr += v * panR[z];
        }
        float l = (mix * mics_[t] + (1 - mix) * dl) * g;
        float r = (mix * mics_[B + t] + (1 - mix) * dr) * g;
        if (!std::isfinite(l)) l = 0;
        if (!std::isfinite(r)) r = 0;
        if (P_.out.limiter) {
            limL_[limPos_] = l;
            limR_[limPos_] = r;
            limAbs_[limPos_] = std::max(std::fabs(l), std::fabs(r));
            limPos_ = (limPos_ + 1) % kLimLook;
            float pk = 0;
            for (int k = 0; k < kLimLook; ++k) pk = std::max(pk, limAbs_[k]);
            const float ceilV = 0.93f;
            float target = pk > ceilV ? ceilV / pk : 1.0f;
            float coef = target < limGain_ ? limAtt : limRel;
            limGain_ += (target - limGain_) * coef;
            l = limL_[limPos_] * limGain_;  // the oldest sample (kLimLook samples of look-ahead)
            r = limR_[limPos_] * limGain_;
            // safety: soft saturation instead of a hard clip for anything left over
            if (std::fabs(l) > 0.98f) l = std::tanh(l);
            if (std::fabs(r) > 0.98f) r = std::tanh(r);
        } else if (realtime_) {
            l = std::clamp(l, -1.0f, 1.0f);
            r = std::clamp(r, -1.0f, 1.0f);
        }
        outL[t] = l;
        outR[t] = r;
        pkL = std::max(pkL, std::fabs(l));
        pkR = std::max(pkR, std::fabs(r));
    }

    // ---------------- visual frames
    if (realtime_ && !snapOffs_.empty()) {
        for (size_t i = 0; i < snapOffs_.size(); ++i) {
            VisualFrame& f = staging_[i];
            f.simSample = bs + snapOffs_[i];
            f.songTime = songTimeOfSample(f.simSample);
            f.playing = playing_;
            f.sustain = sustainVal_ / 127.0f;
            f.sost = sostVal_ / 127.0f;
            f.soft = softVal_ / 127.0f;
        }
        std::lock_guard<std::mutex> lk(frameMtx_);
        for (size_t i = 0; i < snapOffs_.size(); ++i) {
            frames_[frameHead_] = staging_[i];
            frameHead_ = (frameHead_ + 1) % (int)frames_.size();
            frameCount_ = std::min(frameCount_ + 1, (int)frames_.size());
        }
    }

    sim_ += B;
    songTimeAt_ = songTimeOfSample(sim_);
    double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();
    {
        std::lock_guard<std::mutex> lk(statMtx_);
        float load = (float)(el / ((double)B / fs_));
        stats_.load = stats_.load * 0.9f + load * 0.1f;
        stats_.activeNotes = activeNotes;
        stats_.activeStrings = activeStrings;
        stats_.gridPoints = grid;
        stats_.modes = sb_.numModes();
        stats_.lowestMode = sb_.lowestMode();
        stats_.peakL = std::max(pkL, stats_.peakL * 0.9f);
        stats_.peakR = std::max(pkR, stats_.peakR * 0.9f);
    }
}

void Engine::renderRealtime(float* out, int frames) {
    const double speed = std::clamp(P_.out.simSpeed, 0.001f, 1.0f);
    const bool mute = P_.out.muteSlowmo && speed < 0.999;
    float bl[kMaxBlock], br[kMaxBlock];
    for (int i = 0; i < frames; ++i) {
        while (produced_ < (int64_t)readPos_ + 2) {
            processBlock(bl, br);
            for (int t = 0; t < B_; ++t) {
                int idx = (int)((produced_ + t) % ringSize_);
                ring_[(size_t)idx * 2] = bl[t];
                ring_[(size_t)idx * 2 + 1] = br[t];
            }
            produced_ += B_;
        }
        int64_t i0 = (int64_t)readPos_;
        float f = (float)(readPos_ - i0);
        int a = (int)(i0 % ringSize_), b = (int)((i0 + 1) % ringSize_);
        float l = ring_[(size_t)a * 2] * (1 - f) + ring_[(size_t)b * 2] * f;
        float r = ring_[(size_t)a * 2 + 1] * (1 - f) + ring_[(size_t)b * 2 + 1] * f;
        if (mute) l = r = 0;
        out[i * 2] = l;
        out[i * 2 + 1] = r;
        readPos_ += speed;
    }
    heard_ = (int64_t)readPos_;
}

bool Engine::getFrame(int64_t sample, VisualFrame& f) {
    std::lock_guard<std::mutex> lk(frameMtx_);
    if (frameCount_ == 0) return false;
    const int n = (int)frames_.size();
    int best = -1;
    for (int i = 1; i <= frameCount_; ++i) {
        int idx = (frameHead_ - i + n) % n;
        if (frames_[idx].simSample <= sample) { best = idx; break; }
        best = idx;  // oldest fallback
    }
    f = frames_[best];
    return true;
}

}  // namespace phy
